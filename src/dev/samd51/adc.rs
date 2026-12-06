//! The SAM D5x analog-to-digital converter (`samd51.adc`; DS60001507N §45).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST` (0), `ENABLE` (1), `DUALSEL` (4:3), `SLAVEEN` (5), `RUNSTDBY` (6), `ONDEMAND` (7), `PRESCALER` (10:8), `R2R` (15) |
//! | `0x02` | `EVCTRL`: `FLUSHEI`, `STARTEI`, `FLUSHINV`, `STARTINV`, `RESRDYEO`, `WINMONEO` |
//! | `0x03` | `DBGCTRL` |
//! | `0x04` | `INPUTCTRL`: `MUXPOS` (4:0), `DIFFMODE` (7), `MUXNEG` (12:8), `DSEQSTOP` (15) |
//! | `0x06` | `CTRLB`: `LEFTADJ`, `FREERUN`, `CORREN`, `RESSEL` (4:3), `WINMODE` (10:8), `WINSS` (11) |
//! | `0x08`, `0x0a`, `0x0b` | `REFCTRL`, `AVGCTRL` (`SAMPLENUM`, `ADJRES`), `SAMPCTRL` (`SAMPLEN`, `OFFCOMP`) |
//! | `0x0c`, `0x0e` | `WINLT`, `WINUT` |
//! | `0x10`, `0x12` | `GAINCORR`, `OFFSETCORR` |
//! | `0x14` | `SWTRIG`: `FLUSH` (0), `START` (1) |
//! | `0x15`…`0x2b` | reserved in §45.7; on ADC0 the PTC's undocumented registers, kept as storage (below) |
//! | `0x2c`, `0x2d`, `0x2e` | `INTENCLR`, `INTENSET`, `INTFLAG`: `RESRDY` (0), `OVERRUN` (1), `WINMON` (2) |
//! | `0x2f` | `STATUS`: `ADCBUSY` (0), `WCC` (7:2) |
//! | `0x30` | `SYNCBUSY`: always zero |
//! | `0x34`, `0x38`, `0x3c` | `DSEQDATA`, `DSEQCTRL`, `DSEQSTAT` |
//! | `0x40`, `0x44` | `RESULT`, `RESS` |
//! | `0x48` | `CALIB` |
//!
//! # A conversion (§45.6.2)
//!
//! `SWTRIG.START`, a start event, or the end of the previous conversion in
//! free-running mode (`CTRLB.FREERUN`) starts one. The configuration it runs
//! with is latched when it starts — the double buffering of §45.6.3.3, by
//! which a write to `INPUTCTRL`, `CTRLB`, `REFCTRL`, `AVGCTRL`, `SAMPCTRL`,
//! the thresholds or the corrections reads back at once and governs the next
//! conversion, never the one in flight.
//!
//! It takes, in cycles of `GCLK_ADCx` — the object's `clock`, the generic
//! clock channel 40 (ADC0) or 41 (ADC1) a `samd51.clocks` re-rates:
//!
//! ```text
//! 2^(1 + PRESCALER) × samples × (sampling + resolution)  [+ 13 CLK_ADC with CORREN]
//! ```
//!
//! where *sampling* is `SAMPLEN + 1` CLK_ADC cycles, or 4 with
//! `SAMPCTRL.OFFCOMP`; *resolution* is 12, 10 or 8 (`RESSEL`'s 16-bit
//! setting converts 12-bit samples for the accumulator); *samples* is
//! `2^SAMPLENUM`; and the correction latency is counted on every single
//! conversion and on the first of a free-running series only (§45.6.2.8,
//! §45.6.2.13). At the end, `RESULT` is written, `INTFLAG.RESRDY` set, and
//! the DMA request `dma-resrdy` raised; a result written while the previous
//! one is still unread sets `OVERRUN`. Reading `RESULT` clears `RESRDY`,
//! `WINMON` and the DMA request (§45.8.16).
//!
//! # What a conversion reads
//!
//! There is no analogue world behind the pins, so each input is a level in
//! millivolts — the properties below, changed at run time with
//! [`Adc::set_millivolts`] and [`Adc::set_level`] — and a conversion is the
//! ideal transfer function of §45.6.2.7:
//!
//! * single-ended: `min(4095, V+ × 4096 / VREF)`;
//! * differential (`INPUTCTRL.DIFFMODE`): `clamp((V+ − V−) × 2048 / VREF,
//!   −2048, 2047)`, a two's-complement result sign-extended to 16 bits;
//!
//! then shifted down to 10 or 8 bits. `VREF` is `REFCTRL.REFSEL`'s: `INTREF`
//! is `intref-mv` (the 1.0 V `SUPC.VREF.SEL` selects out of reset — the SUPC's
//! selection is not followed), `INTVCC0` half of `vddana-mv`, `INTVCC1`
//! `vddana-mv`, `AREFA`/`AREFB`/`AREFC` `vrefa-mv`/`vrefb-mv`/`vrefc-mv`.
//!
//! The positive multiplexer's internal inputs (§45.8.4) read: `SCALEDCOREVCC`
//! a quarter of `vddcore-mv`, `SCALEDVBAT` a quarter of `vbat-mv`,
//! `SCALEDIOVCC` a quarter of `vddio-mv`, `BANDGAP` 1.1 V (§19.6.2), `PTAT`
//! and `CTAT` `ptat-mv` and `ctat-mv`, and `DAC0` `dac-mv`. The data sheet
//! gives no voltage-against-temperature figure for the two sensors, so they
//! are levels a board sets rather than a temperature the model invents; the
//! NVM calibration row they would be read against is left erased by
//! `samd51.nvmctrl`. A reserved input reads zero volts.
//!
//! # Accumulation, averaging and correction
//!
//! `2^SAMPLENUM` samples are summed and shifted right by `SAMPLENUM − 4`
//! automatic shifts past sixteen samples (Table 45-1) and then by
//! `AVGCTRL.ADJRES` (Table 45-3); `SAMPLENUM` above 10 is reserved and
//! converts one sample. With `CTRLB.CORREN` the result is then
//! `(result − OFFSETCORR) × GAINCORR / 2048` (§45.6.2.13), `OFFSETCORR` a
//! 12-bit two's-complement value and `GAINCORR` a 1.11 fraction, clamped to
//! the result's range. `LEFTADJ` moves a 12-, 10- or 8-bit result to the top
//! of the 16-bit register. `RESS` holds the last single sample.
//!
//! The window monitor compares the right-adjusted result with `WINLT` and
//! `WINUT` in `WINMODE`'s sense — signed in differential mode — setting
//! `INTFLAG.WINMON` on a match; with `CTRLB.WINSS` it judges each sample
//! instead, counting the matches in `STATUS.WCC`.
//!
//! # DMA sequencing (§45.6.3.4)
//!
//! A non-zero `DSEQCTRL` starts a sequence: `DSEQSTAT.BUSY` rises and
//! `DSEQSTAT` takes `DSEQCTRL`'s register bits. While the ADC is idle and a
//! register group remains, the `dma-seq` request is high; each 32-bit write
//! of `DSEQDATA` updates the first remaining group of Table 45-5
//! (`INPUTCTRL`/`CTRLB`, `REFCTRL`/`AVGCTRL`/`SAMPCTRL`, `WINLT`/`WINUT`,
//! `GAINCORR`/`OFFSETCORR`) and clears it. When none remains, `DSEQSTAT` is
//! reloaded from `DSEQCTRL` and, with `AUTOSTART` and no start event, a
//! conversion starts; with `INPUTCTRL.DSEQSTOP` set the sequence ends there
//! instead (the conversion still runs). A write of zero to `DSEQCTRL`, a
//! disable or a reset ends it.
//!
//! # Events
//!
//! The input pins `start` and `flush` are the event inputs, taken on a
//! rising edge — a falling one with `EVCTRL.STARTINV`/`FLUSHINV` — and only
//! with `STARTEI`/`FLUSHEI` set; a flush wins over a simultaneous start
//! (§45.6.6). The output pins `ev-resrdy` and `ev-winmon` pulse (high, then
//! low) when a result is ready or the window matches, with `RESRDYEO` and
//! `WINMONEO`.
//!
//! `SWTRIG.FLUSH` (or a flush event) abandons the conversion in flight and
//! restarts it if one was running or pending, as §45.8.13 says; it also
//! restarts a DMA sequence `DSEQSTOP` ended.
//!
//! # Interrupts
//!
//! The DFP gives each ADC two NVIC lines (`ADCn_OTHER_IRQn`,
//! `ADCn_RESRDY_IRQn`): `other` is `OVERRUN | WINMON`, `resrdy` is `RESRDY`.
//!
//! # Write protection
//!
//! Given `pac` and `perid` (103 for ADC0, 104 for ADC1, the DFP's
//! `ADCn_INSTANCE_ID`), every register but `INTFLAG` is guarded by the PAC
//! (§45.5.8).
//!
//! # The PTC
//!
//! ADC0 serves the peripheral touch controller (§45.1's note; the DFP's
//! `ADC0_TOUCH_IMPLEMENTED`, and `MUXPOS` 0x1F, "PTC output (only on ADC0)").
//! Microchip documents the PTC's registers only inside its QTouch library
//! (§50.6), so this is a **black-box model of what that library does to
//! ADC0**, taken from the BitBox02's released firmware (v9.29.0) run
//! unmodified with ADC0's accesses traced. No Microchip QTouch code or header
//! was read or disassembled; the library was observed only through the bus.
//!
//! What the trace shows, per measurement of one sensor node: the library
//! writes the Y lines to measure to `0x28` (one bit per line — the
//! BitBox02's eight are `Y20`, `Y21`, `Y26`–`Y31`), the X lines to `0x24`
//! (zero: self-capacitance), a compensation setting to `0x1c` (low 16 bits;
//! the bits above change as the library tunes them), `INPUTCTRL` with
//! `MUXPOS` = PTC, `CTRLB` = 10-bit, `AVGCTRL` = 512 samples and `SAMPCTRL`;
//! it enables ADC0, triggers one conversion with `SWTRIG.START`, waits for
//! `RESRDY` and reads `RESULT`. That result is the node's signal. Offsets
//! `0x15`–`0x2b` (reserved in §45.7) are storage that reads back; `0x18` and
//! `0x20` are written as configuration and do nothing here.
//!
//! The model makes `MUXPOS` = PTC sample a level that depends on what was
//! latched at the conversion's start: the selected lines' sensor
//! capacitance (8 pF each for self-capacitance, 2 pF for a mutual node),
//! plus — or, mutual, minus — the finger on them, against the compensation
//! capacitor, at mid-scale when they balance and 205 12-bit codes per pF
//! either side, clamped to the converter's range. The compensation setting is
//! read as four digits, a nibble each, worth 6.75 fF, 67.5 fF, 675 fF and
//! 6.75 pF (the top one two bits wide). All of those numbers are the
//! model's, chosen so that the library's own tuning lands where a real
//! sensor would put it: what was observed is that with a constant zero the
//! library walks the setting down nibble by nibble (`0x1234`, `0x0014`,
//! `0x0004`) — the signal rises as compensation falls — and with this
//! response it settles at its first setting and runs its normal scan, and a
//! 2 pF finger on one line for a third of a second is a tap the firmware
//! acts on. A different silicon gain would move the setting the library
//! picks, not what firmware does with it.
//!
//! The fingers are [`Electrodes`]: femtofarads per Y line, a host object
//! named by the `ptc` property (ADC0 only) and touched through the
//! record/replay seam ([`ptc`]), and carried in the snapshot.
//!
//! # Not modelled
//!
//! * **Host–client operation** (`ADC1.CTRLA.SLAVEEN`, `ADC0.CTRLA.DUALSEL`,
//!   §45.6.3.5): `SLAVEEN` is storage on ADC1 (and reads zero on ADC0); ADC1
//!   is never driven from ADC0's controls.
//! * Of the PTC, anything the library does not observably depend on: the
//!   charge-transfer timing, the series resistors and prescaler the bits of
//!   `0x18`, `0x1c` and `0x20` may select, the driven shield, and noise.
//! * Rail-to-rail operation, reference compensation, `CALIB`'s bias trims,
//!   the debugger halt (`DBGCTRL`), on-demand and standby behaviour: storage
//!   with no effect on an ideal converter.
//! * The reference start-up time and the synchronisation delays: `SYNCBUSY`
//!   reads zero, as on every block here.
//!
//! Sources: the DS chapter above, §19.6.2 for the bandgap; offsets, reset
//! values, interrupt numbers (118–121), the generic clock channels (40, 41)
//! and the DMA triggers (`ADCn_DMAC_ID_RESRDY` 68/70, `_SEQ` 69/71) from the
//! SAMD51 DFP's `component/adc.h`, `instance/adc0.h`, `instance/adc1.h` and
//! `samd51j20a.h` (Apache-2.0, © Microchip Technology Inc.). No emulator
//! source of any licence was consulted.

use crate::core::device::{DeviceClass, Export, ExportId, PropertySpec, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{
    self, Block, Ctx, Ints, Peripheral, Shared, merge, read_regs, write_regs,
};
use crate::machine::validate::{PortDir, PropSchema};

use alloc::format;
use alloc::sync::{Arc, Weak};

const CLASS_NAME: &str = "samd51.adc";
const STATE_VERSION: u32 = 2;

// CTRLA.
const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const SLAVEEN: u32 = 1 << 5;
const CTRLA_MASK: u32 = 0x87fb;

// EVCTRL.
const FLUSHEI: u32 = 1 << 0;
const STARTEI: u32 = 1 << 1;
const FLUSHINV: u32 = 1 << 2;
const STARTINV: u32 = 1 << 3;
const RESRDYEO: u32 = 1 << 4;
const WINMONEO: u32 = 1 << 5;

// INPUTCTRL.
const DIFFMODE: u32 = 1 << 7;
const DSEQSTOP: u32 = 1 << 15;
const INPUTCTRL_MASK: u32 = 0x9f9f;

// CTRLB.
const LEFTADJ: u32 = 1 << 0;
const FREERUN: u32 = 1 << 1;
const CORREN: u32 = 1 << 2;
const WINSS: u32 = 1 << 11;
const CTRLB_MASK: u32 = 0x0f1f;

// SWTRIG.
const FLUSH: u32 = 1 << 0;
const START: u32 = 1 << 1;

// INTFLAG.
const RESRDY: u32 = 1 << 0;
const OVERRUN: u32 = 1 << 1;
const WINMON: u32 = 1 << 2;
const INT_MASK: u32 = 7;

// DSEQCTRL/DSEQSTAT.
const DSEQ_REGS: u32 = 0x1ff;
const AUTOSTART: u32 = 1 << 31;
const DSEQ_BUSY: u32 = 1 << 31;
/// Table 45-5's groups, in the order the DMA words arrive.
const DSEQ_GROUPS: [u32; 4] = [0x003, 0x01c, 0x060, 0x180];

// Register identifiers for the layout.
const R_CTRLA: u32 = 0;
const R_EVCTRL: u32 = 1;
const R_DBGCTRL: u32 = 2;
const R_INPUTCTRL: u32 = 3;
const R_CTRLB: u32 = 4;
const R_REFCTRL: u32 = 5;
const R_AVGCTRL: u32 = 6;
const R_SAMPCTRL: u32 = 7;
const R_WINLT: u32 = 8;
const R_WINUT: u32 = 9;
const R_GAINCORR: u32 = 10;
const R_OFFSETCORR: u32 = 11;
const R_SWTRIG: u32 = 12;
const R_INTENCLR: u32 = 13;
const R_INTENSET: u32 = 14;
const R_INTFLAG: u32 = 15;
const R_STATUS: u32 = 16;
const R_SYNCBUSY: u32 = 17;
const R_DSEQDATA: u32 = 18;
const R_DSEQCTRL: u32 = 19;
const R_DSEQSTAT: u32 = 20;
const R_RESULT: u32 = 21;
const R_RESS: u32 = 22;
const R_CALIB: u32 = 23;
/// The bytes of the window the PTC's registers sit in, each its own
/// identifier `R_PTC + offset`.
const R_PTC: u32 = 0x100;

/// The span of ADC0's map the data sheet leaves reserved (§45.7) and the
/// QTouch library writes — the PTC's registers, which Microchip does not
/// document. Kept as storage on ADC0 so that what the library writes reads
/// back; ADC1 has no touch block (`ADC1_TOUCH_IMPLEMENTED` is 0).
const PTC_FIRST: u32 = 0x15;
const PTC_LAST: u32 = 0x2b;
const PTC_BYTES: usize = (PTC_LAST - PTC_FIRST + 1) as usize;

/// `MUXPOS` selecting the PTC's output (the DFP: "PTC output (only on
/// ADC0)").
const MUX_PTC: u32 = 0x1f;
/// How many Y lines the PTC has (`Y[31:0]`, DS Table 5-1).
pub const PTC_LINES: usize = 32;
/// Where the QTouch library writes the Y lines it measures (a bit each).
const PTC_Y: u32 = 0x28;
/// Where it writes the X lines: zero for a self-capacitance measurement.
const PTC_X: u32 = 0x24;
/// Where it writes the compensation capacitor.
const PTC_CC: u32 = 0x1c;
/// A self-capacitance sensor's own capacitance, in femtofarads.
const PTC_SELF_FF: i64 = 8_000;
/// A mutual-capacitance node's, in femtofarads.
const PTC_MUTUAL_FF: i64 = 2_000;
/// 12-bit codes per picofarad of imbalance.
const PTC_GAIN: i64 = 205;

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00 | 0x01 => (R_CTRLA, 0x00, 2),
        0x02 => (R_EVCTRL, 0x02, 1),
        0x03 => (R_DBGCTRL, 0x03, 1),
        0x04 | 0x05 => (R_INPUTCTRL, 0x04, 2),
        0x06 | 0x07 => (R_CTRLB, 0x06, 2),
        0x08 => (R_REFCTRL, 0x08, 1),
        0x0a => (R_AVGCTRL, 0x0a, 1),
        0x0b => (R_SAMPCTRL, 0x0b, 1),
        0x0c | 0x0d => (R_WINLT, 0x0c, 2),
        0x0e | 0x0f => (R_WINUT, 0x0e, 2),
        0x10 | 0x11 => (R_GAINCORR, 0x10, 2),
        0x12 | 0x13 => (R_OFFSETCORR, 0x12, 2),
        0x14 => (R_SWTRIG, 0x14, 1),
        0x2c => (R_INTENCLR, 0x2c, 1),
        0x2d => (R_INTENSET, 0x2d, 1),
        0x2e => (R_INTFLAG, 0x2e, 1),
        0x2f => (R_STATUS, 0x2f, 1),
        0x30..=0x33 => (R_SYNCBUSY, 0x30, 4),
        0x34..=0x37 => (R_DSEQDATA, 0x34, 4),
        0x38..=0x3b => (R_DSEQCTRL, 0x38, 4),
        0x3c..=0x3f => (R_DSEQSTAT, 0x3c, 4),
        0x40 | 0x41 => (R_RESULT, 0x40, 2),
        0x44 | 0x45 => (R_RESS, 0x44, 2),
        0x48 | 0x49 => (R_CALIB, 0x48, 2),
        PTC_FIRST..=PTC_LAST => (R_PTC + at, at, 1),
        _ => return None,
    })
}

/// External analog inputs per ADC (`AIN0`…`AIN15`).
pub const AIN: usize = 16;

/// The bandgap's level, in millivolts (§19.6.2: "BANDGAP=1.1V").
pub const BANDGAP_MV: u32 = 1100;

/// An internal level the multiplexer can select, for [`Adc::set_level`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Rail {
    /// VDDANA, the analog supply (`vddana-mv`).
    Vddana,
    /// VDDCORE, of which `SCALEDCOREVCC` is a quarter (`vddcore-mv`).
    Vddcore,
    /// VBAT, of which `SCALEDVBAT` is a quarter (`vbat-mv`).
    Vbat,
    /// VDDIO, of which `SCALEDIOVCC` is a quarter (`vddio-mv`).
    Vddio,
    /// The internal reference `INTREF` selects (`intref-mv`).
    Intref,
    /// The VREFA pin (`vrefa-mv`).
    Vrefa,
    /// The VREFB pin (`vrefb-mv`).
    Vrefb,
    /// The VREFC pin (`vrefc-mv`).
    Vrefc,
    /// The PTAT temperature sensor's output (`ptat-mv`).
    Ptat,
    /// The CTAT temperature sensor's output (`ctat-mv`).
    Ctat,
    /// The DAC's output 0 (`dac-mv`).
    Dac0,
}

/// The levels behind the multiplexers, in millivolts. Part of the snapshot:
/// they are what the outside world has set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Analog {
    ain: [u32; AIN],
    vddana: u32,
    vddcore: u32,
    vbat: u32,
    vddio: u32,
    intref: u32,
    vrefa: u32,
    vrefb: u32,
    vrefc: u32,
    ptat: u32,
    ctat: u32,
    dac0: u32,
    /// What a finger adds to each PTC Y line, in femtofarads.
    touch: [u32; PTC_LINES],
}

impl Analog {
    fn slot(&mut self, which: Rail) -> &mut u32 {
        match which {
            Rail::Vddana => &mut self.vddana,
            Rail::Vddcore => &mut self.vddcore,
            Rail::Vbat => &mut self.vbat,
            Rail::Vddio => &mut self.vddio,
            Rail::Intref => &mut self.intref,
            Rail::Vrefa => &mut self.vrefa,
            Rail::Vrefb => &mut self.vrefb,
            Rail::Vrefc => &mut self.vrefc,
            Rail::Ptat => &mut self.ptat,
            Rail::Ctat => &mut self.ctat,
            Rail::Dac0 => &mut self.dac0,
        }
    }

    fn words(&self) -> [u32; AIN + 11] {
        let mut w = [0u32; AIN + 11];
        w[..AIN].copy_from_slice(&self.ain);
        w[AIN..].copy_from_slice(&[
            self.vddana,
            self.vddcore,
            self.vbat,
            self.vddio,
            self.intref,
            self.vrefa,
            self.vrefb,
            self.vrefc,
            self.ptat,
            self.ctat,
            self.dac0,
        ]);
        w
    }

    fn from_words(w: &[u32; AIN + 11]) -> Analog {
        let mut ain = [0u32; AIN];
        ain.copy_from_slice(&w[..AIN]);
        Analog {
            ain,
            vddana: w[AIN],
            vddcore: w[AIN + 1],
            vbat: w[AIN + 2],
            vddio: w[AIN + 3],
            intref: w[AIN + 4],
            vrefa: w[AIN + 5],
            vrefb: w[AIN + 6],
            vrefc: w[AIN + 7],
            ptat: w[AIN + 8],
            ctat: w[AIN + 9],
            dac0: w[AIN + 10],
            touch: [0; PTC_LINES],
        }
    }

    /// The positive multiplexer's input `mux`, in millivolts.
    fn positive(&self, mux: u32) -> u32 {
        match mux {
            0x00..=0x0f => self.ain[mux as usize],
            0x18 => self.vddcore / 4,
            0x19 => self.vbat / 4,
            0x1a => self.vddio / 4,
            0x1b => BANDGAP_MV,
            0x1c => self.ptat,
            0x1d => self.ctat,
            0x1e => self.dac0,
            _ => 0,
        }
    }

    /// The negative multiplexer's input `mux`: `AIN0`…`AIN7` or ground.
    fn negative(&self, mux: u32) -> u32 {
        match mux {
            0x00..=0x07 => self.ain[mux as usize],
            _ => 0,
        }
    }

    /// The reference `REFSEL` names, in millivolts; never zero.
    fn reference(&self, refsel: u32) -> u32 {
        let mv = match refsel {
            0x0 => self.intref,
            0x2 => self.vddana / 2,
            0x4 => self.vrefa,
            0x5 => self.vrefb,
            0x6 => self.vrefc,
            _ => self.vddana,
        };
        mv.max(1)
    }
}

/// What a conversion runs with, latched when it starts (§45.6.3.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Conf {
    inputctrl: u32,
    ctrlb: u32,
    refctrl: u32,
    avgctrl: u32,
    sampctrl: u32,
    winlt: u32,
    winut: u32,
    gaincorr: u32,
    offsetcorr: u32,
    prescaler: u32,
    /// ADC0's PTC: the Y lines, the X lines and the compensation capacitor
    /// the library selected (module docs, "The PTC").
    ptc_y: u32,
    ptc_x: u32,
    ptc_cc: u32,
}

impl Conf {
    fn bits(&self) -> u32 {
        match self.ctrlb >> 3 & 3 {
            2 => 10,
            3 => 8,
            _ => 12,
        }
    }

    fn samplenum(&self) -> u32 {
        match self.avgctrl & 0xf {
            n @ 0..=0xa => n,
            _ => 0,
        }
    }

    fn samples(&self) -> u64 {
        1 << self.samplenum()
    }

    fn diff(&self) -> bool {
        self.inputctrl & DIFFMODE != 0
    }

    /// `GCLK_ADC` cycles per `CLK_ADC` cycle.
    fn divisor(&self) -> u64 {
        2 << self.prescaler
    }

    /// `GCLK_ADC` cycles for the whole conversion, `first` of a series.
    fn duration(&self, first: bool) -> u64 {
        let sampling = if self.sampctrl & 0x80 != 0 {
            4
        } else {
            u64::from(self.sampctrl & 0x3f) + 1
        };
        let per = sampling + u64::from(self.bits());
        let corr = if self.ctrlb & CORREN != 0 && first { 13 } else { 0 };
        self.divisor() * (self.samples() * per + corr)
    }

    /// The width the final result is clamped to.
    fn result_bits(&self) -> u32 {
        if self.ctrlb >> 3 & 3 == 1 && self.samplenum() > 0 {
            16
        } else if self.samplenum() > 0 {
            // Accumulating without RESSEL's 16-bit setting: the sum still
            // lands in the 16-bit register (§45.6.2.9's precision column).
            (self.bits() + self.samplenum().min(4)).min(16)
        } else {
            self.bits()
        }
    }

    /// The PTC's output, as a 12-bit code: see the module docs.
    fn ptc_code(&self, analog: &Analog) -> i64 {
        let (y, x, cc) = (self.ptc_y, self.ptc_x, self.ptc_cc);
        if y == 0 {
            return 0;
        }
        // The compensation capacitor, in hundredths of a femtofarad: four
        // binary-coded digits, each worth ten of the one below (the
        // assumption the module docs state).
        let comp = i64::from(cc & 0xf) * 675
            + i64::from(cc >> 4 & 0xf) * 6_750
            + i64::from(cc >> 8 & 0xf) * 67_500
            + i64::from(cc >> 12 & 3) * 675_000;
        let finger: i64 = (0..PTC_LINES)
            .filter(|&n| y >> n & 1 != 0)
            .map(|n| i64::from(analog.touch[n]))
            .sum();
        let lines = i64::from(y.count_ones());
        // Self capacitance: the sensor and a finger against the
        // compensation; mutual: a finger takes charge away.
        let sensed = if x == 0 {
            lines * PTC_SELF_FF + finger
        } else {
            lines * PTC_MUTUAL_FF - finger
        } * 100;
        (2048 + (sensed - comp) * PTC_GAIN / 100_000).clamp(0, 4095)
    }

    /// One sample of `analog`, as a signed code of `bits()` bits.
    fn sample(&self, analog: &Analog) -> i32 {
        if !self.diff() && self.inputctrl & 0x1f == MUX_PTC {
            return (self.ptc_code(analog) >> (12 - self.bits())) as i32;
        }
        let vref = i64::from(analog.reference(self.refctrl & 0xf));
        let vp = i64::from(analog.positive(self.inputctrl & 0x1f));
        let code = if self.diff() {
            let vn = i64::from(analog.negative(self.inputctrl >> 8 & 0x1f));
            ((vp - vn) * 2048).div_euclid(vref).clamp(-2048, 2047)
        } else {
            (vp * 4096 / vref).min(4095)
        };
        (code >> (12 - self.bits())) as i32
    }

    /// Whether `v` (right-adjusted, signed in differential mode) matches the
    /// window.
    fn window(&self, v: i32) -> bool {
        let bits = self.result_bits();
        let thr = |raw: u32| -> i32 {
            let m = raw & ((1u32 << bits) - 1);
            if self.diff() {
                // The top significant bit is the sign (§45.6.2.12).
                let sh = 32 - bits;
                ((m << sh) as i32) >> sh
            } else {
                m as i32
            }
        };
        let (lt, ut) = (thr(self.winlt), thr(self.winut));
        match self.ctrlb >> 8 & 7 {
            1 => v > lt,
            2 => v < ut,
            3 => lt < v && v < ut,
            4 => !(lt < v && v < ut),
            _ => false,
        }
    }

    /// The accumulated, corrected result of `sum` over `samples()` samples:
    /// the right-adjusted value and the register's 16 bits.
    fn finish(&self, sum: i64) -> (i32, u32) {
        let n = self.samplenum();
        let shift = n.saturating_sub(4) + (self.avgctrl >> 4 & 7);
        let mut v = sum >> shift;
        let bits = self.result_bits();
        let (lo, hi) = if self.diff() {
            (-(1i64 << (bits - 1)), (1i64 << (bits - 1)) - 1)
        } else {
            (0, (1i64 << bits) - 1)
        };
        if self.ctrlb & CORREN != 0 {
            let off = ((self.offsetcorr << 20) as i32 >> 20) as i64;
            let gain = i64::from(self.gaincorr & 0xfff);
            v = ((v - off) * gain) >> 11;
        }
        let v = v.clamp(lo, hi) as i32;
        let mut reg = v as u32 & 0xffff;
        if self.ctrlb & LEFTADJ != 0 && bits < 16 {
            reg = (reg << (16 - bits)) & 0xffff;
        }
        (v, reg)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    evctrl: u32,
    dbgctrl: u32,
    inputctrl: u32,
    ctrlb: u32,
    refctrl: u32,
    avgctrl: u32,
    sampctrl: u32,
    winlt: u32,
    winut: u32,
    gaincorr: u32,
    offsetcorr: u32,
    ints: Ints,
    wcc: u32,
    dseqctrl: u32,
    dseqstat: u32,
    result: u32,
    ress: u32,
    calib: u32,
    /// ADC0's PTC window, as written.
    ptc: [u8; PTC_BYTES],
    /// A result is in `RESULT` that no bus read has taken: the DMA request,
    /// and what makes the next one an overrun.
    unread: bool,
    /// The conversion in flight, its configuration and when it ends.
    busy: Option<(Conf, u64)>,
    /// A start arrived while a conversion was in flight.
    pending: bool,
    /// The next conversion is the first of a free-running series.
    first: bool,
    /// The event inputs' levels, for their edges.
    start_in: bool,
    flush_in: bool,
    tick: u64,
}

impl State {
    fn fresh(tick: u64, dbgctrl: u32, start_in: bool, flush_in: bool) -> State {
        State {
            ctrla: 0,
            evctrl: 0,
            dbgctrl,
            inputctrl: 0,
            ctrlb: 0,
            refctrl: 0,
            avgctrl: 0,
            sampctrl: 0,
            winlt: 0,
            winut: 0,
            gaincorr: 0,
            offsetcorr: 0,
            ints: Ints::default(),
            wcc: 0,
            dseqctrl: 0,
            dseqstat: 0,
            result: 0,
            ress: 0,
            calib: 0,
            ptc: [0; PTC_BYTES],
            unread: false,
            busy: None,
            pending: false,
            first: true,
            start_in,
            flush_in,
            tick,
        }
    }

    fn enabled(&self) -> bool {
        self.ctrla & ENABLE != 0
    }

    fn conf(&self) -> Conf {
        Conf {
            inputctrl: self.inputctrl,
            ctrlb: self.ctrlb,
            refctrl: self.refctrl,
            avgctrl: self.avgctrl,
            sampctrl: self.sampctrl,
            winlt: self.winlt,
            winut: self.winut,
            gaincorr: self.gaincorr,
            offsetcorr: self.offsetcorr,
            prescaler: self.ctrla >> 8 & 7,
            ptc_y: self.ptc_reg(PTC_Y, 4),
            ptc_x: self.ptc_reg(PTC_X, 4),
            ptc_cc: self.ptc_reg(PTC_CC, 2),
        }
    }

    /// A PTC register of the window, `len` bytes little-endian from `at`.
    fn ptc_reg(&self, at: u32, len: u32) -> u32 {
        (0..len).fold(0, |v, i| {
            v | u32::from(self.ptc[(at + i - PTC_FIRST) as usize]) << (8 * i)
        })
    }

    /// Start a conversion now, or note one for when the one in flight ends.
    fn start(&mut self) {
        if !self.enabled() {
            return;
        }
        if self.busy.is_some() {
            self.pending = true;
            return;
        }
        let conf = self.conf();
        let first = self.first;
        self.first = conf.ctrlb & FREERUN == 0;
        self.busy = Some((conf, self.tick + conf.duration(first)));
    }

    /// Abandon the conversion in flight and resume (§45.8.13).
    fn flush(&mut self) {
        let was = self.busy.take().is_some() || self.pending;
        self.pending = false;
        self.first = true;
        self.wcc = 0;
        if self.dseqctrl & DSEQ_REGS != 0 && self.dseqstat & DSEQ_BUSY == 0 && self.enabled() {
            self.dseqstat = DSEQ_BUSY | (self.dseqctrl & DSEQ_REGS);
        }
        if was || (self.enabled() && self.ctrlb & FREERUN != 0) {
            self.start();
        }
    }

    /// Whether the DMA sequencing request is up.
    fn seq_request(&self) -> bool {
        self.dseqstat & DSEQ_BUSY != 0 && self.dseqstat & DSEQ_REGS != 0 && self.busy.is_none()
    }

    /// A DMA write of `data` to `DSEQDATA` (Table 45-5).
    fn dseq_data(&mut self, data: u32) {
        if self.dseqstat & DSEQ_BUSY == 0 {
            return;
        }
        let Some(group) = DSEQ_GROUPS
            .iter()
            .copied()
            .find(|g| self.dseqstat & g != 0)
        else {
            return;
        };
        let st = self.dseqstat;
        let lo = data & 0xffff;
        let hi = data >> 16;
        match group {
            0x003 => {
                if st & 0x001 != 0 {
                    self.inputctrl = lo & INPUTCTRL_MASK;
                }
                if st & 0x002 != 0 {
                    self.ctrlb = hi & CTRLB_MASK;
                }
            }
            0x01c => {
                if st & 0x004 != 0 {
                    self.refctrl = data & 0x8f;
                }
                if st & 0x008 != 0 {
                    self.avgctrl = data >> 16 & 0x7f;
                }
                if st & 0x010 != 0 {
                    self.sampctrl = data >> 24 & 0xbf;
                }
            }
            0x060 => {
                if st & 0x020 != 0 {
                    self.winlt = lo;
                }
                if st & 0x040 != 0 {
                    self.winut = hi;
                }
            }
            _ => {
                if st & 0x080 != 0 {
                    self.gaincorr = lo & 0xfff;
                }
                if st & 0x100 != 0 {
                    self.offsetcorr = hi & 0xfff;
                }
            }
        }
        self.dseqstat &= !group;
        if self.dseqstat & DSEQ_REGS == 0 {
            if self.inputctrl & DSEQSTOP != 0 {
                self.dseqstat = 0;
            } else {
                self.dseqstat = DSEQ_BUSY | (self.dseqctrl & DSEQ_REGS);
            }
            if self.dseqctrl & AUTOSTART != 0 && self.evctrl & STARTEI == 0 {
                self.start();
            }
        }
    }

    /// The conversion in flight has ended with `conf`: write the result.
    /// Returns which output events to pulse (`RESRDY`, `WINMON` bits).
    fn complete(&mut self, conf: Conf, analog: &Analog) -> u32 {
        let n = conf.samples();
        let mut sum = 0i64;
        let mut last = 0i32;
        let mut matches = 0u32;
        for _ in 0..n {
            last = conf.sample(analog);
            sum += i64::from(last);
            if conf.ctrlb & WINSS != 0 && conf.window(last) {
                matches += 1;
            }
        }
        let (value, reg) = conf.finish(sum);
        let mut events = RESRDY;
        if self.unread {
            self.ints.flag |= OVERRUN;
        }
        self.result = reg;
        self.ress = last as u32 & 0xffff;
        self.unread = true;
        self.ints.flag |= RESRDY;
        let win = if conf.ctrlb & WINSS != 0 {
            self.wcc = matches.min(0x3f);
            matches != 0
        } else {
            conf.window(value)
        };
        if win {
            self.ints.flag |= WINMON;
            events |= WINMON;
        }
        events
    }

    fn reset_regs(&mut self) {
        *self = State::fresh(self.tick, self.dbgctrl, self.start_in, self.flush_in);
    }
}

/// ADC0's PTC electrodes: what a finger adds to each Y line, in
/// femtofarads. A host object, shared by the device that reads it and the
/// host that touches it (`ptc::open`), so the touch crosses into the machine
/// through the record/replay seam and nowhere else.
#[derive(Debug)]
pub struct Electrodes {
    touch: Mutex<[u32; PTC_LINES]>,
}

impl Default for Electrodes {
    fn default() -> Electrodes {
        Electrodes::new()
    }
}

impl Electrodes {
    /// Nothing touching.
    #[must_use]
    pub fn new() -> Electrodes {
        Electrodes {
            touch: Mutex::with_rank(LockRank::DEVICE, [0; PTC_LINES]),
        }
    }

    /// Put `femtofarads` of finger on Y line `line` (0 lifts it). A line
    /// past `Y31` is ignored. Takes effect at the next conversion to end.
    pub fn set(&self, line: usize, femtofarads: u32) {
        if let Some(slot) = self.touch.lock().get_mut(line) {
            *slot = femtofarads;
        }
    }

    /// What every Y line has on it, `Y0` first.
    #[must_use]
    pub fn levels(&self) -> [u32; PTC_LINES] {
        *self.touch.lock()
    }

    fn restore(&self, levels: [u32; PTC_LINES]) {
        *self.touch.lock() = levels;
    }
}

/// The build's named PTC touch ports — the same rendezvous `keypad::keys`
/// and `ft6x06::touch` use: a name travels from the machine file into
/// ADC0's constructor, and the host and the device resolve it against the
/// build's own [`HostObjects`](crate::core::hosts::HostObjects).
pub mod ptc {
    use super::{Electrodes, PTC_LINES};
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;
    use crate::core::record::{Channel, FnSink, InputSink};

    /// The kind a touch port is filed under in a build's [`HostObjects`].
    pub const KIND: HostKind = HostKind::door("ptc", make_sink);

    /// How many bytes one recorded change is: the Y line, then the
    /// femtofarads on it as a little-endian `u32`. A level: the payload says
    /// what is on the line now. A longer payload is several, in order; a
    /// trailing partial one is discarded.
    pub const RECORD_BYTES: usize = 5;

    /// The port `name` in `hosts`, created on first mention: the host side.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if another kind of host object holds the name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Electrodes>> {
        hosts.open(KIND, name, Electrodes::new)
    }

    /// The port `name` in the build `props` belong to: the device side. A
    /// `Props` that belongs to no build gets private electrodes.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<Electrodes>> {
        props.host(KIND, name, Electrodes::new)
    }

    /// Every open name, in order.
    #[must_use]
    pub fn names(hosts: &HostObjects) -> Vec<String> {
        hosts.names(KIND)
    }

    /// One change, encoded for [`channel`].
    #[must_use]
    pub fn contact(line: u8, femtofarads: u32) -> [u8; RECORD_BYTES] {
        let [a, b, c, d] = femtofarads.to_le_bytes();
        [line, a, b, c, d]
    }

    /// The record/replay channel the port `name` is touched through:
    /// `ptc:<name>`.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `electrodes`.
    /// No rewind hook: a finger is a level, and the level is in ADC0's
    /// snapshot.
    #[must_use]
    pub fn sink(electrodes: &Arc<Electrodes>) -> Arc<dyn InputSink> {
        let electrodes = Arc::clone(electrodes);
        Arc::new(FnSink::new("ptc", move |payload: &[u8]| {
            let (changes, _partial) = payload.as_chunks::<RECORD_BYTES>();
            for [line, a, b, c, d] in changes {
                if usize::from(*line) < PTC_LINES {
                    electrodes.set(usize::from(*line), u32::from_le_bytes([*a, *b, *c, *d]));
                }
            }
        }))
    }

    fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Electrodes>().ok()?))
    }
}

/// What a `samd51.adc` publishes for a sibling that drives one of its
/// internal levels — the DAC, whose output 0 is the `DAC0` input: an opaque
/// handle to the block, downcast to `Shared<Adc>`, whose
/// [`Adc::set_level`] it calls.
pub const ADC_PORT: ExportId = ExportId(0x5602);

/// A SAM D5x ADC.
#[derive(Debug)]
pub struct Adc {
    /// ADC0 (`false`) or ADC1 (`true`): which has `SLAVEEN`.
    client: bool,
    /// The levels the properties set, for a reset to leave alone and a
    /// snapshot to carry.
    analog: Mutex<Analog>,
    state: Mutex<State>,
    /// The shared half, for [`ADC_PORT`].
    me: Mutex<Weak<Shared<Adc>>>,
    /// ADC0's PTC electrodes, the host object `ptc` names; `None` on a
    /// board that names none, whose sensors nobody ever touches.
    electrodes: Option<Arc<Electrodes>>,
}

impl Adc {
    /// The PTC electrodes this ADC reads, if the board named some.
    #[must_use]
    pub fn electrodes(&self) -> Option<&Arc<Electrodes>> {
        self.electrodes.as_ref()
    }

    /// Set what external input `AINn` reads, in millivolts. Takes effect at
    /// the next conversion to end. An input past `AIN15` is ignored.
    pub fn set_millivolts(&self, channel: usize, mv: u32) {
        if let Some(slot) = self.analog.lock().ain.get_mut(channel) {
            *slot = mv;
        }
    }

    /// What external input `AINn` reads, in millivolts.
    #[must_use]
    pub fn millivolts(&self, channel: usize) -> Option<u32> {
        self.analog.lock().ain.get(channel).copied()
    }

    /// Set an internal level or a reference, in millivolts.
    pub fn set_level(&self, which: Rail, mv: u32) {
        *self.analog.lock().slot(which) = mv;
    }

    /// `RESULT` as it stands, without the read's side effects.
    #[must_use]
    pub fn result(&self) -> u32 {
        self.state.lock().result
    }

    fn drive(&self, ctx: &mut Ctx<'_>, events: u32) {
        let (resrdy, seq, evctrl) = {
            let s = self.state.lock();
            (s.unread, s.seq_request(), s.evctrl)
        };
        ctx.drive(0, Level::from_bool(resrdy));
        ctx.drive(1, Level::from_bool(seq));
        for (bit, eo, line) in [(RESRDY, RESRDYEO, 2), (WINMON, WINMONEO, 3)] {
            if events & bit != 0 && evctrl & eo != 0 {
                ctx.drive(line, Level::High);
                ctx.drive(line, Level::Low);
            }
        }
    }
}

impl Peripheral for Adc {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn attached(&self, shared: &Arc<Shared<Self>>) {
        *self.me.lock() = Arc::downgrade(shared);
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        if which != ADC_PORT {
            return None;
        }
        let me = self.me.lock().upgrade()?;
        Some(Export::Opaque(me))
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // Every register but INTFLAG is protected (§45.5.8).
        periph::exempt_ranges(offset, &[(0x2e, 0x2f)])
    }

    fn read(&self, ctx: &mut Ctx<'_>, offset: u32, mask: u32, debug: bool) -> u32 {
        let mut took = false;
        let word = {
            let mut s = self.state.lock();
            read_regs(offset, mask, layout, |id| match id {
                R_CTRLA => {
                    if self.client {
                        s.ctrla
                    } else {
                        s.ctrla & !SLAVEEN
                    }
                }
                R_EVCTRL => s.evctrl,
                R_DBGCTRL => s.dbgctrl,
                R_INPUTCTRL => s.inputctrl,
                R_CTRLB => s.ctrlb,
                R_REFCTRL => s.refctrl,
                R_AVGCTRL => s.avgctrl,
                R_SAMPCTRL => s.sampctrl,
                R_WINLT => s.winlt,
                R_WINUT => s.winut,
                R_GAINCORR => s.gaincorr,
                R_OFFSETCORR => s.offsetcorr,
                R_INTENCLR | R_INTENSET => s.ints.en,
                R_INTFLAG => s.ints.flag,
                R_STATUS => s.wcc << 2 | u32::from(s.busy.is_some()),
                R_DSEQCTRL => s.dseqctrl,
                R_DSEQSTAT => s.dseqstat,
                R_RESULT => {
                    if !debug {
                        s.ints.flag &= !(RESRDY | WINMON);
                        took = s.unread;
                        s.unread = false;
                    }
                    s.result
                }
                R_RESS => s.ress,
                R_CALIB => s.calib,
                id if id >= R_PTC && !self.client => {
                    u32::from(s.ptc[(id - R_PTC - PTC_FIRST) as usize])
                }
                _ => 0,
            })
        };
        if took {
            self.drive(ctx, 0);
        }
        word
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        {
            let mut s = self.state.lock();
            write_regs(offset, value, mask, layout, |id, v, m| match id {
                R_CTRLA => {
                    if v & SWRST != 0 {
                        s.reset_regs();
                        return;
                    }
                    let was = s.enabled();
                    let live = if was { ENABLE } else { CTRLA_MASK };
                    let mut ctrla = (s.ctrla & !live) | (merge(s.ctrla, v, m) & live);
                    if !self.client {
                        ctrla &= !SLAVEEN;
                    }
                    s.ctrla = ctrla & CTRLA_MASK;
                    if was && !s.enabled() {
                        s.busy = None;
                        s.pending = false;
                        s.dseqstat = 0;
                        s.first = true;
                    }
                }
                // Enable-protected (§45.6.2.1).
                R_EVCTRL if !s.enabled() => s.evctrl = merge(s.evctrl, v, m) & 0x3f,
                R_DBGCTRL => s.dbgctrl = merge(s.dbgctrl, v, m) & 1,
                R_INPUTCTRL => s.inputctrl = merge(s.inputctrl, v, m) & INPUTCTRL_MASK,
                R_CTRLB => s.ctrlb = merge(s.ctrlb, v, m) & CTRLB_MASK,
                R_REFCTRL => s.refctrl = merge(s.refctrl, v, m) & 0x8f,
                R_AVGCTRL => s.avgctrl = merge(s.avgctrl, v, m) & 0x7f,
                R_SAMPCTRL => s.sampctrl = merge(s.sampctrl, v, m) & 0xbf,
                R_WINLT => s.winlt = merge(s.winlt, v, m) & 0xffff,
                R_WINUT => s.winut = merge(s.winut, v, m) & 0xffff,
                R_GAINCORR => s.gaincorr = merge(s.gaincorr, v, m) & 0xfff,
                R_OFFSETCORR => s.offsetcorr = merge(s.offsetcorr, v, m) & 0xfff,
                R_SWTRIG => {
                    // A flush wins over a start in the same write.
                    if v & FLUSH != 0 {
                        s.flush();
                    } else if v & START != 0 {
                        s.start();
                    }
                }
                R_INTENCLR => s.ints.clear_enable(v),
                R_INTENSET => s.ints.set_enable(v, INT_MASK),
                R_INTFLAG => s.ints.ack(v),
                // Only a 32-bit access reaches the sequencer (§45.6.3.4).
                R_DSEQDATA if m == u32::MAX => s.dseq_data(v),
                R_DSEQCTRL => {
                    s.dseqctrl = merge(s.dseqctrl, v, m) & (DSEQ_REGS | AUTOSTART);
                    if s.dseqctrl & DSEQ_REGS != 0 {
                        s.inputctrl &= !DSEQSTOP;
                        if s.enabled() && s.dseqstat & DSEQ_BUSY == 0 {
                            s.dseqstat = DSEQ_BUSY | (s.dseqctrl & DSEQ_REGS);
                        }
                    } else {
                        s.dseqstat = 0;
                    }
                }
                R_CALIB if !s.enabled() => s.calib = merge(s.calib, v, m) & 0x0777,
                id if id >= R_PTC && !self.client => {
                    s.ptc[(id - R_PTC - PTC_FIRST) as usize] = v as u8;
                }
                _ => {}
            });
        }
        self.drive(ctx, 0);
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &["other", "resrdy"]
    }

    fn irq(&self) -> u32 {
        let p = self.state.lock().ints.pending();
        u32::from(p & (OVERRUN | WINMON) != 0) | u32::from(p & RESRDY != 0) << 1
    }

    fn outputs(&self) -> &[&'static str] {
        &["dma-resrdy", "dma-seq", "ev-resrdy", "ev-winmon"]
    }

    fn input(&self, port: &str) -> Option<u32> {
        match port {
            "start" => Some(0),
            "flush" => Some(1),
            _ => None,
        }
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        {
            let mut s = self.state.lock();
            let high = level.is_high();
            let (old, inv, ei) = if line == 0 {
                (core::mem::replace(&mut s.start_in, high), STARTINV, STARTEI)
            } else {
                (core::mem::replace(&mut s.flush_in, high), FLUSHINV, FLUSHEI)
            };
            let inverted = s.evctrl & inv != 0;
            let edge = if inverted { old && !high } else { !old && high };
            if edge && s.evctrl & ei != 0 {
                if line == 0 {
                    s.start();
                } else {
                    s.flush();
                }
            }
        }
        self.drive(ctx, 0);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        self.drive(ctx, 0);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        *s = State::fresh(s.tick, 0, s.start_in, s.flush_in);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [
            s.ctrla, s.evctrl, s.dbgctrl, s.inputctrl, s.ctrlb, s.refctrl, s.avgctrl, s.sampctrl,
            s.winlt, s.winut, s.gaincorr, s.offsetcorr,
        ] {
            w.write_u32(v)?;
        }
        s.ints.save(w)?;
        for v in [s.wcc, s.dseqctrl, s.dseqstat, s.result, s.ress, s.calib] {
            w.write_u32(v)?;
        }
        w.write_bytes(&s.ptc)?;
        w.write_u32(
            u32::from(s.unread)
                | u32::from(s.pending) << 1
                | u32::from(s.first) << 2
                | u32::from(s.start_in) << 3
                | u32::from(s.flush_in) << 4
                | u32::from(s.busy.is_some()) << 5,
        )?;
        let (conf, end) = s.busy.unwrap_or_default();
        for v in [
            conf.inputctrl,
            conf.ctrlb,
            conf.refctrl,
            conf.avgctrl,
            conf.sampctrl,
            conf.winlt,
            conf.winut,
            conf.gaincorr,
            conf.offsetcorr,
            conf.prescaler,
            conf.ptc_y,
            conf.ptc_x,
            conf.ptc_cc,
        ] {
            w.write_u32(v)?;
        }
        w.write_u64(end)?;
        w.write_u64(s.tick)?;
        for v in self.analog.lock().words() {
            w.write_u32(v)?;
        }
        // Where the fingers are is machine state like any level: a restore
        // puts them back.
        let touch = self.electrodes.as_ref().map(|e| e.levels()).unwrap_or_default();
        for v in touch {
            w.write_u32(v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0, 0, false, false);
        s.ctrla = r.read_u32()? & CTRLA_MASK;
        s.evctrl = r.read_u32()? & 0x3f;
        s.dbgctrl = r.read_u32()? & 1;
        s.inputctrl = r.read_u32()? & INPUTCTRL_MASK;
        s.ctrlb = r.read_u32()? & CTRLB_MASK;
        s.refctrl = r.read_u32()? & 0x8f;
        s.avgctrl = r.read_u32()? & 0x7f;
        s.sampctrl = r.read_u32()? & 0xbf;
        s.winlt = r.read_u32()? & 0xffff;
        s.winut = r.read_u32()? & 0xffff;
        s.gaincorr = r.read_u32()? & 0xfff;
        s.offsetcorr = r.read_u32()? & 0xfff;
        s.ints = Ints::load(r, INT_MASK)?;
        s.wcc = r.read_u32()? & 0x3f;
        s.dseqctrl = r.read_u32()? & (DSEQ_REGS | AUTOSTART);
        s.dseqstat = r.read_u32()? & (DSEQ_REGS | DSEQ_BUSY);
        s.result = r.read_u32()? & 0xffff;
        s.ress = r.read_u32()? & 0xffff;
        s.calib = r.read_u32()? & 0x0777;
        let ptc = r.read_bytes()?;
        if ptc.len() != PTC_BYTES {
            return Err(Error::State(format!(
                "a saved PTC window of {} bytes, not {PTC_BYTES}",
                ptc.len()
            )));
        }
        s.ptc.copy_from_slice(ptc);
        let flags = r.read_u32()?;
        s.unread = flags & 1 != 0;
        s.pending = flags & 2 != 0;
        s.first = flags & 4 != 0;
        s.start_in = flags & 8 != 0;
        s.flush_in = flags & 16 != 0;
        let conf = Conf {
            inputctrl: r.read_u32()? & INPUTCTRL_MASK,
            ctrlb: r.read_u32()? & CTRLB_MASK,
            refctrl: r.read_u32()? & 0x8f,
            avgctrl: r.read_u32()? & 0x7f,
            sampctrl: r.read_u32()? & 0xbf,
            winlt: r.read_u32()? & 0xffff,
            winut: r.read_u32()? & 0xffff,
            gaincorr: r.read_u32()? & 0xfff,
            offsetcorr: r.read_u32()? & 0xfff,
            prescaler: r.read_u32()? & 7,
            ptc_y: r.read_u32()?,
            ptc_x: r.read_u32()?,
            ptc_cc: r.read_u32()? & 0xffff,
        };
        let end = r.read_u64()?;
        if flags & 32 != 0 {
            s.busy = Some((conf, end));
        }
        s.tick = r.read_u64()?;
        let mut words = [0u32; AIN + 11];
        for v in &mut words {
            *v = r.read_u32()?;
        }
        *self.analog.lock() = Analog::from_words(&words);
        let mut touch = [0u32; PTC_LINES];
        for v in &mut touch {
            *v = r.read_u32()?;
        }
        if let Some(e) = &self.electrodes {
            e.restore(touch);
        }
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        s.busy.map(|(_, end)| end.max(s.tick + 1))
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        // The levels first: the locks share a rank and are never nested.
        let mut analog = *self.analog.lock();
        if let Some(e) = &self.electrodes {
            analog.touch = e.levels();
        }
        let events = {
            let mut s = self.state.lock();
            if to <= s.tick {
                return;
            }
            match s.busy {
                Some((conf, end)) if end <= to => {
                    s.tick = end;
                    s.busy = None;
                    let events = s.complete(conf, &analog);
                    if s.pending || (conf.ctrlb & FREERUN != 0 && s.ctrlb & FREERUN != 0) {
                        s.pending = false;
                        s.start();
                    }
                    events
                }
                _ => {
                    s.tick = to;
                    return;
                }
            }
        };
        self.drive(ctx, events);
    }
}

const MV_PROPS: [(&str, &str); 11] = [
    ("vddana-mv", "VDDANA, the INTVCC references' supply, in millivolts (default 3300)"),
    ("vddcore-mv", "VDDCORE, which SCALEDCOREVCC reads a quarter of (default 1200)"),
    ("vbat-mv", "VBAT, which SCALEDVBAT reads a quarter of (default 3300)"),
    ("vddio-mv", "VDDIO, which SCALEDIOVCC reads a quarter of (default 3300)"),
    ("intref-mv", "the internal reference INTREF selects (default 1000, SUPC's reset 1V0)"),
    ("vrefa-mv", "the VREFA pin (default VDDANA)"),
    ("vrefb-mv", "the VREFB pin (default VDDANA)"),
    ("vrefc-mv", "the VREFC pin (default VDDANA)"),
    ("ptat-mv", "the PTAT temperature sensor's output (default 0)"),
    ("ctat-mv", "the CTAT temperature sensor's output (default 0)"),
    ("dac-mv", "the DAC's output 0 (default 0)"),
];

/// The `samd51.adc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x ADC: 12-bit conversions of millivolt levels, averaging, correction, window, DMA sequencing",
    properties: &[
        PropertySpec {
            name: "ptc",
            kind: ValueKind::Str,
            required: false,
            summary: "ADC0 only: the host object the PTC's electrodes are touched through (`ptc::open`)",
        },
        PropertySpec {
            name: "client",
            kind: ValueKind::Bool,
            required: false,
            summary: "this is ADC1, the instance with CTRLA.SLAVEEN (default false)",
        },
        PropertySpec {
            name: "ain-mv",
            kind: ValueKind::List,
            required: false,
            summary: "AIN0..AIN15's levels in millivolts, indexed by input (default 0)",
        },
        PropertySpec {
            name: "vddana-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[0].1,
        },
        PropertySpec {
            name: "vddcore-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[1].1,
        },
        PropertySpec {
            name: "vbat-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[2].1,
        },
        PropertySpec {
            name: "vddio-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[3].1,
        },
        PropertySpec {
            name: "intref-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[4].1,
        },
        PropertySpec {
            name: "vrefa-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[5].1,
        },
        PropertySpec {
            name: "vrefb-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[6].1,
        },
        PropertySpec {
            name: "vrefc-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[7].1,
        },
        PropertySpec {
            name: "ptat-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[8].1,
        },
        PropertySpec {
            name: "ctat-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[9].1,
        },
        PropertySpec {
            name: "dac-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[10].1,
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

/// The largest level a property may give: 10 V is past anything a SAM D5x
/// pin survives, and keeps the arithmetic far from overflow.
const MAX_MV: u64 = 10_000;

fn millivolts(prop: &str, v: u64) -> Result<u32> {
    if v > MAX_MV {
        return Err(Error::Property(format!(
            "`{prop}` is {v} mV; a SAM D5x analog input stays under {MAX_MV}"
        )));
    }
    Ok(v as u32)
}

fn build(props: &Props) -> Result<Block<Adc>> {
    periph::build(props, |r, props| {
        let client = r.or("client", false)?;
        let mut ain = [0u32; AIN];
        if let Some(items) = r.optional_list("ain-mv")? {
            if items.len() > AIN {
                return Err(Error::Property(format!(
                    "`ain-mv` lists {} inputs, and an ADC has {AIN}",
                    items.len()
                )));
            }
            for (slot, v) in ain.iter_mut().zip(items) {
                *slot = millivolts("ain-mv", v.to_uint("ain-mv")?)?;
            }
        }
        let mut mv = |name: &str, default: u32| -> Result<u32> {
            match r.optional::<u64>(name)? {
                Some(v) => millivolts(name, v),
                None => Ok(default),
            }
        };
        let vddana = mv("vddana-mv", 3300)?;
        let analog = Analog {
            ain,
            vddana,
            vddcore: mv("vddcore-mv", 1200)?,
            vbat: mv("vbat-mv", 3300)?,
            vddio: mv("vddio-mv", 3300)?,
            intref: mv("intref-mv", 1000)?,
            vrefa: mv("vrefa-mv", vddana)?,
            vrefb: mv("vrefb-mv", vddana)?,
            vrefc: mv("vrefc-mv", vddana)?,
            ptat: mv("ptat-mv", 0)?,
            ctat: mv("ctat-mv", 0)?,
            dac0: mv("dac-mv", 0)?,
            touch: [0; PTC_LINES],
        };
        let electrodes = match r.optional_str("ptc")? {
            Some(_) if client => {
                return Err(crate::core::error::Error::Config {
                    at: alloc::string::String::from(CLASS_NAME),
                    message: alloc::string::String::from(
                        "`ptc` is ADC0's: ADC1 has no touch block (ADC1_TOUCH_IMPLEMENTED is 0)",
                    ),
                });
            }
            Some(name) => Some(ptc::attach(props, name)?),
            None => None,
        };
        Ok(Adc {
            client,
            analog: Mutex::with_rank(LockRank::DEVICE, analog),
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0, 0, false, false)),
            me: Mutex::with_rank(LockRank::WIRE, Weak::new()),
            electrodes,
        })
    })
}

glue!(build, {
    let mut s = periph::schema(CLASS_NAME, &["other", "resrdy"])
        .prop(PropSchema::new("client", ValueKind::Bool))
        .prop(PropSchema::new("ptc", ValueKind::Str))
        .prop(PropSchema::new("ain-mv", ValueKind::List));
    for (name, _) in MV_PROPS {
        s = s.prop(PropSchema::new(name, ValueKind::Uint));
    }
    s.port("dma-resrdy", PortDir::Out)
        .port("dma-seq", PortDir::Out)
        .port("ev-resrdy", PortDir::Out)
        .port("ev-winmon", PortDir::Out)
        .port("start", PortDir::In)
        .port("flush", PortDir::In)
});

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn adc(props: Props) -> Block<Adc> {
        build(&props).unwrap()
    }

    /// Enable, start one conversion and run it to the end.
    fn convert(a: &Block<Adc>) -> u32 {
        a.poke_n(0x14, 1, START);
        let at = a.next_event_tick().expect("a conversion is under way");
        periph::run_for(a, at - a.current_tick());
        a.peek_n(0x40, 2)
    }

    #[test]
    fn a_single_conversion_takes_its_cycles_and_reads_the_input() {
        let a = adc(Props::new().with("ain-mv", alloc::vec![crate::core::props::Value::from(1650u64)]));
        a.poke_n(0x08, 1, 3); // REFCTRL: INTVCC1, VDDANA = 3.3 V
        a.poke_n(0x2d, 1, RESRDY); // INTENSET
        a.poke_n(0x00, 2, ENABLE);
        a.poke_n(0x14, 1, START);
        assert_eq!(a.peek_n(0x2f, 1) & 1, 1, "ADCBUSY");
        // DIV2, one sampling cycle, twelve bits: 2 × 13.
        assert_eq!(a.next_event_tick(), Some(26));
        periph::run_for(&a, 25);
        assert_eq!(a.irq(), 0);
        periph::run_for(&a, 1);
        assert_eq!(a.irq(), 0b10, "the RESRDY line");
        assert_eq!(a.debug_peek_n(0x40, 2), 2048);
        assert_eq!(a.irq(), 0b10, "a debugger's read clears nothing");
        assert_eq!(a.peek_n(0x40, 2), 2048);
        assert_eq!(a.irq(), 0);
        assert_eq!(a.peek_n(0x2e, 1), 0);
    }

    #[test]
    fn resolution_left_adjust_and_differential() {
        let a = adc(Props::new().with(
            "ain-mv",
            alloc::vec![
                crate::core::props::Value::from(825u64),
                crate::core::props::Value::from(1650u64),
            ],
        ));
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        assert_eq!(convert(&a), 1024);
        a.poke_n(0x06, 2, 3 << 3); // 8-bit
        assert_eq!(convert(&a), 64);
        a.poke_n(0x06, 2, 2 << 3 | LEFTADJ); // 10-bit, left-adjusted
        assert_eq!(convert(&a), 256 << 6);
        // AIN0 − AIN1 = −825 mV against 3.3 V: −512, sign-extended.
        a.poke_n(0x06, 2, 0);
        a.poke_n(0x04, 2, DIFFMODE | 1 << 8);
        assert_eq!(convert(&a), (-512i32 as u32) & 0xffff);
    }

    #[test]
    fn internal_inputs_and_references() {
        let a = adc(Props::new());
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        a.poke_n(0x04, 2, 0x1a); // SCALEDIOVCC: 825 mV
        assert_eq!(convert(&a), 1024);
        a.poke_n(0x04, 2, 0x1b); // BANDGAP: 1100 mV
        assert_eq!(convert(&a), 1100 * 4096 / 3300);
        a.poke_n(0x08, 1, 0); // INTREF, 1.0 V: the bandgap is above it
        assert_eq!(convert(&a), 4095);
        a.peripheral().set_level(Rail::Intref, 2000);
        assert_eq!(convert(&a), 1100 * 4096 / 2000);
    }

    #[test]
    fn averaging_and_correction() {
        let a = adc(Props::new().with("ain-mv", alloc::vec![crate::core::props::Value::from(1000u64)]));
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        let one = convert(&a);
        assert_eq!(one, 1000 * 4096 / 3300);
        // 16 samples summed, divided by 16 with ADJRES: one sample's code.
        a.poke_n(0x0a, 1, 4 << 4 | 4);
        a.poke_n(0x06, 2, 1 << 3);
        a.poke_n(0x14, 1, START);
        assert_eq!(a.next_event_tick().unwrap() - a.current_tick(), 2 * 16 * 13);
        periph::run_for(&a, 2 * 16 * 13);
        assert_eq!(a.peek_n(0x40, 2), one);
        // Accumulated only: the sum.
        a.poke_n(0x0a, 1, 4);
        assert_eq!(convert(&a), 16 * one);
        // Offset 10, gain 1.5: (one − 10) × 1.5.
        a.poke_n(0x0a, 1, 0);
        a.poke_n(0x06, 2, CORREN);
        a.poke_n(0x12, 2, 10);
        a.poke_n(0x10, 2, 0xc00);
        assert_eq!(convert(&a), (one - 10) * 3 / 2);
    }

    #[test]
    fn the_window_monitor_and_overrun() {
        let a = adc(Props::new().with("ain-mv", alloc::vec![crate::core::props::Value::from(1650u64)]));
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x0c, 2, 1000); // WINLT
        a.poke_n(0x0e, 2, 3000); // WINUT
        a.poke_n(0x06, 2, 3 << 8); // inside
        a.poke_n(0x2d, 1, WINMON | OVERRUN);
        a.poke_n(0x00, 2, ENABLE);
        a.poke_n(0x14, 1, START);
        periph::run_for(&a, 26);
        assert_eq!(a.peek_n(0x2e, 1), RESRDY | WINMON);
        assert_eq!(a.irq(), 0b01);
        // A second result over the unread first is an overrun.
        a.poke_n(0x14, 1, START);
        periph::run_for(&a, 26);
        assert_ne!(a.peek_n(0x2e, 1) & OVERRUN, 0);
        let _ = a.peek_n(0x40, 2);
        assert_eq!(a.peek_n(0x2e, 1), OVERRUN, "RESULT's read leaves OVERRUN");
        a.poke_n(0x2e, 1, OVERRUN);
        a.poke_n(0x06, 2, 4 << 8); // outside: no match
        a.poke_n(0x14, 1, START);
        periph::run_for(&a, 26);
        assert_eq!(a.peek_n(0x2e, 1), RESRDY);
    }

    #[test]
    fn free_running_converts_back_to_back_and_a_flush_restarts() {
        let a = adc(Props::new());
        a.poke_n(0x06, 2, FREERUN);
        a.poke_n(0x00, 2, ENABLE);
        a.poke_n(0x14, 1, START);
        periph::run_for(&a, 26);
        let _ = a.peek_n(0x40, 2);
        assert_eq!(a.next_event_tick(), Some(52));
        periph::run_for(&a, 10);
        a.poke_n(0x14, 1, FLUSH);
        assert_eq!(a.next_event_tick(), Some(36 + 26), "restarted from the flush");
    }

    #[test]
    fn the_double_buffer_latches_at_the_start() {
        let a = adc(Props::new().with(
            "ain-mv",
            alloc::vec![
                crate::core::props::Value::from(825u64),
                crate::core::props::Value::from(1650u64),
            ],
        ));
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        a.poke_n(0x14, 1, START);
        a.poke_n(0x04, 2, 1); // AIN1, for the next one
        periph::run_for(&a, 26);
        assert_eq!(a.peek_n(0x40, 2), 1024);
        assert_eq!(convert(&a), 2048);
    }

    #[test]
    fn dma_sequencing_walks_the_groups() {
        let a = adc(Props::new().with(
            "ain-mv",
            alloc::vec![
                crate::core::props::Value::from(825u64),
                crate::core::props::Value::from(1650u64),
            ],
        ));
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        // INPUTCTRL and REFCTRL in the sequence, autostart.
        a.poke(0x38, AUTOSTART | 0x5);
        assert_eq!(a.peek(0x3c), DSEQ_BUSY | 0x5);
        assert!(a.peripheral().state.lock().seq_request());
        a.poke(0x34, 1); // INPUTCTRL = AIN1
        assert_eq!(a.peek(0x3c), DSEQ_BUSY | 0x4);
        a.poke(0x34, 3); // REFCTRL = INTVCC1: the sequence ends and autostarts
        assert_eq!(a.peek(0x3c), DSEQ_BUSY | 0x5, "reloaded");
        assert_eq!(a.peek_n(0x2f, 1) & 1, 1);
        assert!(!a.peripheral().state.lock().seq_request(), "no request mid-conversion");
        periph::run_for(&a, 26);
        assert_eq!(a.peek_n(0x40, 2), 2048);
        assert!(a.peripheral().state.lock().seq_request());
        // A 16-bit write does not reach the sequencer.
        a.poke_n(0x34, 2, 0);
        assert_eq!(a.peek(0x3c), DSEQ_BUSY | 0x5);
        a.poke(0x38, 0);
        assert_eq!(a.peek(0x3c), 0);
    }

    #[test]
    fn enable_protection_swrst_and_the_client_bit() {
        let a = adc(Props::new());
        a.poke_n(0x00, 2, ENABLE | SLAVEEN | 3 << 8);
        assert_eq!(a.peek_n(0x00, 2), ENABLE | 3 << 8, "ADC0 has no SLAVEEN");
        a.poke_n(0x00, 2, ENABLE | 5 << 8);
        assert_eq!(a.peek_n(0x00, 2), ENABLE | 3 << 8, "PRESCALER is enable-protected");
        a.poke_n(0x02, 1, STARTEI);
        assert_eq!(a.peek_n(0x02, 1), 0);
        a.poke_n(0x03, 1, 1);
        a.poke_n(0x00, 2, SWRST);
        assert_eq!(a.peek_n(0x00, 2), 0);
        assert_eq!(a.peek_n(0x03, 1), 1, "DBGCTRL survives SWRST");
        let b = adc(Props::new().with("client", true));
        b.poke_n(0x00, 2, SLAVEEN);
        assert_eq!(b.peek_n(0x00, 2), SLAVEEN);
    }

    #[test]
    fn a_start_event_converts() {
        let a = adc(Props::new());
        a.poke_n(0x02, 1, STARTEI);
        a.poke_n(0x00, 2, ENABLE);
        a.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        assert_eq!(a.peek_n(0x2f, 1) & 1, 1);
        a.shared().run(|p, ctx| p.set_input(ctx, 0, Level::Low));
        periph::run_for(&a, 26);
        assert_eq!(a.peek_n(0x2e, 1), RESRDY);
    }

    #[test]
    fn adc0_keeps_the_ptc_window_and_adc1_has_none() {
        let a = adc(Props::new());
        a.poke(0x20, 0xfc30_0000);
        assert_eq!(a.peek(0x20), 0xfc30_0000);
        a.poke_n(0x14, 1, 0); // SWTRIG's byte is not part of it
        a.poke_n(0x15, 1, 0x5a);
        assert_eq!(a.peek(0x14), 0x5a << 8);
        let b = adc(Props::new().with("client", true));
        b.poke(0x20, 0xfc30_0000);
        assert_eq!(b.peek(0x20), 0);
        let c = adc(Props::new());
        periph::round_trip(&a, &c);
        assert_eq!(c.peek(0x20), 0xfc30_0000);
    }

    /// One PTC measurement as the QTouch library makes it (module docs):
    /// Y lines, no X lines, a compensation setting, `MUXPOS` = PTC, 10-bit,
    /// 512 samples.
    fn ptc_measure(a: &Block<Adc>, y: u32, cc: u32) -> u32 {
        a.poke(0x28, y);
        a.poke(0x24, 0);
        a.poke(0x1c, 0x000b_0000 | cc);
        a.poke_n(0x04, 2, 0x181f);
        a.poke_n(0x06, 2, 0x0010);
        a.poke_n(0x0a, 1, 0x09);
        a.poke_n(0x00, 2, ENABLE);
        convert(a)
    }

    #[test]
    fn the_ptc_balances_the_sensor_against_compensation_and_a_finger_raises_it() {
        let hosts = Arc::new(crate::core::hosts::HostObjects::new());
        let a = adc(Props::new().with("ptc", "ptc").with_hosts(Arc::clone(&hosts)));
        let e = ptc::open(&hosts, "ptc").unwrap();
        // 0x1234 is 8.33 pF of compensation against 8 pF: just under
        // mid-scale; less compensation reads higher.
        let at_1234 = ptc_measure(&a, 1 << 26, 0x1234);
        let at_1134 = ptc_measure(&a, 1 << 26, 0x1134);
        assert!(at_1234 < 8192 && at_1234 > 7000, "{at_1234}");
        assert!(at_1134 > at_1234);
        // A 2 pF finger on Y26: 410 12-bit codes, a 16th of them per 10-bit
        // code accumulated sixteenfold.
        e.set(26, 2000);
        let touched = ptc_measure(&a, 1 << 26, 0x1234);
        assert_eq!(touched - at_1234, 410 / 4 * 16, "{touched}");
        // On another line it is not seen.
        assert_eq!(ptc_measure(&a, 1 << 27, 0x1234), at_1234);
        // A recorded contact lifts it.
        let sink = ptc::sink(&e);
        sink.deliver(&ptc::contact(26, 0));
        assert_eq!(ptc_measure(&a, 1 << 26, 0x1234), at_1234);
        // No lines selected: nothing measured.
        assert_eq!(ptc_measure(&a, 0, 0x1234), 0);
    }

    #[test]
    fn the_fingers_are_in_the_snapshot_and_adc1_has_no_ptc() {
        let hosts = Arc::new(crate::core::hosts::HostObjects::new());
        let a = adc(Props::new().with("ptc", "ptc").with_hosts(Arc::clone(&hosts)));
        ptc::open(&hosts, "ptc").unwrap().set(30, 1500);
        let other = Arc::new(crate::core::hosts::HostObjects::new());
        let b = adc(Props::new().with("ptc", "ptc").with_hosts(Arc::clone(&other)));
        periph::round_trip(&a, &b);
        assert_eq!(ptc::open(&other, "ptc").unwrap().levels()[30], 1500);
        assert!(build(&Props::new().with("client", true).with("ptc", "ptc")).is_err());
    }

    #[test]
    fn properties_are_checked() {
        assert!(build(&Props::new().with("vddana-mv", 20_000u64)).is_err());
        let many: alloc::vec::Vec<_> =
            (0..17).map(|_| crate::core::props::Value::from(0u64)).collect();
        assert!(build(&Props::new().with("ain-mv", many)).is_err());
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = adc(Props::new());
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        a.peripheral().set_millivolts(3, 1234);
        a.poke_n(0x14, 1, START);
        periph::run_for(&a, 10);
        let b = adc(Props::new());
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().millivolts(3), Some(1234));
        assert_eq!(b.next_event_tick(), a.next_event_tick());
        a.reset(ResetKind::Warm);
        assert_eq!(a.peek_n(0x00, 2), 0);
    }
}
