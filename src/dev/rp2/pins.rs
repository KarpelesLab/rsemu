//! The RP2350's pins: one bank of pads, its IO mux and its interrupts.
//!
//! Not a device class. [`PinBank`] is the object the four pin-facing classes
//! share, and [`IoBank`] is the device both IO blocks are — `rp.io-bank0`
//! ([`io_bank0`](super::io_bank0)) and `rp.io-qspi` ([`io_qspi`](super::io_qspi))
//! differ in how many pins they decode and what the pins are called, which is
//! a [`Shape`] and a name table.
//!
//! # Who owns what
//!
//! A pin's level is a function of three register blocks: the IO mux
//! (`GPIOn_CTRL`: function select and the four overrides), the pad control
//! (pulls, input enable, output disable, isolation) and whatever the selected
//! function is driving — the SIO's `GPIO_OUT`/`GPIO_OE` for function 5. Three
//! devices each holding a third of that, and calling one another on every
//! write, is three locks and an ordering problem. So **the bank owns all of
//! it**, behind one lock:
//!
//! * the IO block ([`IoBank`]) *is* the bank: it owns the pins' wires, the
//!   interrupt outputs and the snapshot, and publishes the bank as
//!   [`PIN_BANK`];
//! * `rp.pads` ([`pads`](super::pads)) is a register view of the bank's pad
//!   controls ([`PinBank::pad`], [`PinBank::pad_write`]);
//! * `rp.sio` ([`sio`](super::sio)) is a register view of the bank's SIO
//!   output and output-enable words ([`PinBank::sio_write`]) and of the
//!   resolved inputs ([`PinBank::inputs`]);
//! * a peripheral whose signals leave through the mux — `rp.pio`
//!   ([`pio`](super::pio)) is the first — holds a [`PinFunction`] and is a
//!   [`PinClient`]: see "Peripheral functions" below.
//!
//! The two views fetch the bank at bind time, by the object name a property
//! gives them, through [`BindCtx::export_as`](crate::machine::BindCtx::export_as)
//! — the tree's idiom for a handle that is neither a region, a wire nor a
//! clock. A view never holds a lock of its own across a call into the bank,
//! and the bank holds none across a call outward (`CLAUDE.md`, the
//! re-entrancy contract): [`PinBank::refresh`] computes under the lock,
//! releases it, and only then drives a wire.
//!
//! # A pin
//!
//! Each pin is one bidirectional port. From the inside out (datasheet §9,
//! Figure 45 and §9.7):
//!
//! 1. **The function.** `FUNCSEL` = 5 selects the SIO, whose `GPIO_OUT` and
//!    `GPIO_OE` bits are the output and output enable. A function some device
//!    has claimed ([`PinBank::function`]) presents that device's level and
//!    output enable for the pin: the HSTX (0), the SPIs (1), the UARTs (2
//!    and 11), the I2Cs (3), the PWM slices (4) and the PIO blocks (6–8)
//!    all do on the catalog board. Every other function — the clock inputs
//!    and outputs, trace, the USB power signals — presents nothing, so a
//!    pin handed to one is simply not driven.
//! 2. **The overrides.** `OUTOVER` and `OEOVER` invert or force the two;
//!    `GPIOn_STATUS.OUTTOPAD`/`OETOPAD` report the result.
//! 3. **The pad.** `OD` disables the output stage whatever the mux says.
//!    `PUE`/`PDE` are the pull resistors, which hold the pin when the stage is
//!    off; both at once is the bus keeper (§9.6.1), which holds the pin where
//!    it last was. `IE` enables the input buffer: without it the pin reads 0.
//! 4. **The isolation latch** (§9.7). While `ISO` is clear the latch is
//!    transparent. While it is set, the output enable, output level, pulls
//!    and input enable the pad sees are the ones presented *before* it was
//!    set — which, from power-on, are the pad's reset values. That is why a
//!    Bank 0 pin does nothing until `gpio_set_function` clears `ISO`, and why
//!    QSPI `CSn` (reset: pull-up, input enabled) reads 1 from the first cycle.
//!    The input path is not isolated.
//! 5. **The wire.** The pad presents a [`Drive`]: a strong level, a weak one
//!    for a pull — the pad's own, or a board's pull-up where a peripheral
//!    says there is one ([`PinBank::set_board_pull_ups`]) — or Hi-Z. On a net that resolves itself
//!    ([`NetMode::Resolved`](crate::core::wire::NetMode)) the pin reads the
//!    net back, so an external driver, a board pull-up and the pad's own
//!    resistor all combine as they do in copper. Elsewhere the pin reads its
//!    own stage when that is driving, else whatever a wire into the pin
//!    delivers, else its pull.
//! 6. **Back in.** `INFROMPAD` is the pad level gated by `IE`. `INOVER`
//!    stands between it and the peripherals (the SIO's `GPIO_IN` included);
//!    `IRQOVER` stands between it and the interrupt logic.
//!
//! # Interrupts (§9.5)
//!
//! Four events per pin, four bits per pin in `INTR`: level low, level high,
//! edge low, edge high. The level bits are live; the edge bits latch and are
//! write-one-to-clear. Each destination — processor 0, processor 1 and
//! dormant wake — has an enable (`INTE`), a force (`INTF`) and a status
//! (`INTS = (INTR & INTE) | INTF`). `irq0` and `irq1` are the OR of each
//! processor's `INTS`, and `dormant_wake` the OR of the third's: the line
//! that restarts a dormant oscillator (`rp.xosc`, `rp.rosc`).
//!
//! # Peripheral functions
//!
//! The seam a peripheral uses to reach the pins, in three parts:
//!
//! * **Driving.** [`PinBank::function`] hands out the [`PinFunction`] for a
//!   `FUNCSEL` value: one output word and one output-enable word, a bit per
//!   pin, which the mux presents on every pin whose `FUNCSEL` names that
//!   function. [`PinBank::drive_function`] updates the bits in a mask — so two
//!   devices that share a function number on different pins (both UARTs are
//!   function 2) each own their bits — and propagates only when a pin that
//!   currently selects the function changed, so a peripheral toggling a
//!   signal nobody has muxed out costs two atomic stores. The words are the
//!   peripheral's output, not the bank's registers, and survive its reset.
//!   They are in its snapshot all the same: a waveform's word is its level
//!   as of the last time anybody looked ("Waveforms", below), which nothing
//!   in its source says, and the pads were last computed from exactly it.
//! * **Reading.** [`PinBank::inputs_now`] is every pin's input after
//!   `INOVER` — what PIO and the SIO see whatever function is selected
//!   (§9.8), and what a peripheral input is the OR of over the pins that
//!   select it.
//! * **Watching.** A [`PinClient`] registered with [`PinBank::watch`] is told
//!   when an input in its mask changed level, so nothing polls, and is told
//!   before and after a `GPIOn_CTRL` write (the mux may have moved a pin to
//!   or from its function: [`PinFunction::selected`] says which pins it has)
//!   so that a lazily advanced peripheral can catch up before its output is
//!   switched through. Every hook is called with **no lock of the bank's
//!   held**; a client may call back into the bank.
//!
//! * **Connected or not.** A peripheral reaches the outside only through a
//!   pin. [`PinFunction::carried`] is the pins whose pad passes the
//!   function's output on, and [`PinFunction::listening`] the pins whose
//!   input buffer feeds it; a UART whose TX is carried nowhere transmits to
//!   nobody, and a peripheral input is the OR of the pins listening for it —
//!   zero for none (§9.4). Both are lock-free masks kept current by every
//!   `GPIOn_CTRL` and pad write, so asking costs a load. [`table`] is Table
//!   677: which pin carries which signal.
//!
//! # Waveforms
//!
//! Some outputs move without anybody writing a register: a PWM slice's
//! compare outputs, a UART's shift register, an SPI frame, the HSTX's
//! stream. Driving each edge as it happens
//! would be an event per edge — up to 75 million a second for a PWM slice —
//! for a signal that, on most boards most of the time, nothing looks at. So
//! such a peripheral is a [`PinWave`]: it does not drive, it *answers* "what
//! is on these pins at tick *t*, and when does that next change", and the
//! bank asks only as often as somebody can tell:
//!
//! * **A pin nobody observes** costs nothing until it is read. A read of
//!   `GPIO_IN` or `GPIOn_STATUS` asks the source for the level at the
//!   instant of the read — the reading processor's own position
//!   ([`PinBank::now`]) — so software polling a PWM pin sees the waveform,
//!   exactly, with no event ever scheduled.
//! * **A pin somebody observes** gets every edge as an event on its own
//!   clk_sys cycle. *Observed* ([`PinFunction::watched`]) means one of three
//!   things: a wire is connected to the pin (a board's jumper to another
//!   pin, an LED, a test's probe); a GPIO interrupt is enabled on it, for
//!   any destination; or a [`PinClient`] says it samples the pin on its own
//!   clock ([`PinClient::observed`] — a PIO block, for the pins its enabled
//!   programs read). The bank is then a lazily advanced device on clk_sys
//!   whose next event is the earliest such edge; at it the sources are asked
//!   again, the pads recomputed, the wires driven, edges latched into `INTR`
//!   and the clients told — all standing on the tick of the edge.
//!
//! A few microseconds of host time an observed edge — each is a scheduling
//! round of its own, like a PIO pad change (`rp.pwm` has the measurement);
//! nothing otherwise. The
//! IO block needs `clock = clk_sys` for any of it: without a clock the bank
//! carries levels only and a waveform shows as of the last register access.
//!
//! `INTR`'s raw edge bits latch every edge of a pin with **no** interrupt
//! enabled and nothing else observing it all the same, as the detectors do
//! on the part — without making that waveform eager. The edges are worked
//! out when somebody could tell ([`PinBank::settle_lazy`]): at a read of
//! `INTR`, `INTS`, `GPIO_IN` or a pin's `STATUS`, at a write to the IO
//! block, and before the source moves on from where it could still be
//! asked about them. Each is a few questions of the source a pin — a pin
//! leaves the question once both its edge bits are set, which on an
//! unacknowledged pin is at once — so polling the raw latch of a 75 MHz
//! PWM output costs what polling the pin does. A source that cannot say
//! when an unobserved pin next changes (the HSTX) is asked only for its
//! levels at those instants.
//!
//! # Not modelled
//!
//! * Peripheral functions that have not claimed theirs, as above. On the
//!   QSPI bank's pins (Table 679) the UARTs claim functions 2 and 11 for
//!   connection only ([`table::qspi_uart`]); its I2C function (3) is not
//!   claimed, and the bank carries no waveform.
//! * The Non-secure half: `IRQSUMMARY_*_NONSECURE` read zero and every pin
//!   reports in the Secure summary, as with `ACCESSCTRL.GPIO_NSMASK` at its
//!   reset value. There are no `*_NS` interrupt outputs.
//! * Drive strength, slew rate, the Schmitt trigger and `VOLTAGE_SELECT`:
//!   stored, and without effect on a two-valued wire.
//! * Erratum RP2350-E9 (the pull-down that latches high).
//! * A reset distinction among *machine* resets: the isolation latches and
//!   `ISO` bits survive a watchdog or system reset on silicon (§9.7); here
//!   every machine reset is the power-on one. The `RESETS` lines, below, do
//!   make the distinction.
//!
//! # The `RESETS` lines
//!
//! One bank holds the state of two resettable blocks, and each has its own
//! bit in `RESETS.RESET` and its own entry point here. Neither is the
//! power-on reset [`PinBank::reset`] is.
//!
//! | Line | Entry point | Returns to reset | Spares |
//! | --- | --- | --- | --- |
//! | `IO_BANK0` / `IO_QSPI` (the IO block's `reset` input) | [`PinBank::reset_io`] | every `GPIOn_CTRL` (`FUNCSEL` = NULL, no override), `INTE`/`INTF` for all three destinations, the latched edge bits of `INTR` | the pad registers, the SIO's `GPIO_OUT`/`GPIO_OE` (the SIO has no bit in `RESETS`), what the outside world holds the pins at, the peripheral functions' own outputs |
//! | `PADS_BANK0` / `PADS_QSPI` (`rp.pads`' `reset` input) | [`PinBank::reset_pads`] | every pad register's pulls, input enable, output disable, drive, Schmitt and slew bits | **`ISO`**, and with it the isolation latch of every isolated pad |
//!
//! §9.7 is explicit about the second row: "The ISO control bits are not reset
//! by the PADS register block reset driven by the RESETS control registers:
//! resetting the PADS register block returns non-isolated pads to their reset
//! state, but has no effect on isolated pads." So a Bank 0 pad firmware had
//! un-isolated reads `0x016` after `reset_block(RESET_PADS_BANK0)`, not the
//! `0x116` of power-on, and its pin goes to the reset pull-down; an isolated
//! pad's register goes back to its reset value and its pin does not move.
//! This is what the boot ROM relies on when it sets `ISO` on every Bank 0 pad
//! and *then* resets the pads and the IO mux, "to not disturb any external
//! hardware".
//!
//! Resetting the IO block makes every pin select no function, so a pin that
//! is not isolated stops being driven and falls to its pull. While the line
//! is high the IO block's registers read zero and ignore writes
//! ([`resetin`]); the pins go on being sampled, and the SIO
//! still reads them.
//!
//! # Sources
//!
//! The RP2350 datasheet §9 "GPIO" (§9.3 reset state, §9.5 interrupts, §9.6
//! pads, §9.7 isolation latches, §9.11 registers); pico-sdk
//! `hardware/regs/io_bank0.h`, `io_qspi.h`, `pads_bank0.h`, `pads_qspi.h`
//! (BSD-3-Clause) for offsets, masks and reset values, and
//! `hardware_gpio/gpio.c` for the sequences firmware performs. The
//! `IRQOVER`-before-the-detectors placement follows the RP2040 datasheet's
//! `IRQFROMPAD`/`IRQTOPROC` pair, which the RP2350 register kept half of. No
//! emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::any::Any;
use core::fmt;

use crate::core::device::{Device, DeviceClass, Export, ExportId, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef, RequesterId};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU32, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Drive, FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::rp2::alias::{AliasOp, Aliased, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::validate::port_index;
use crate::machine::{BindCtx, Instance};

/// The handle an IO block publishes for `rp.pads` and `rp.sio` to hold: its
/// [`PinBank`], as an [`Export::Opaque`]. An id of this module's own, outside
/// the range `core` allocates from.
pub const PIN_BANK: ExportId = ExportId(0x5210);

/// The most pins a bank decodes: Bank 0 on the QFN-80 package.
pub const MAX_PINS: usize = 48;

/// The most `INTR`/`INTE`/`INTF`/`INTS` words a bank has: eight pins a word.
const MAX_GROUPS: usize = MAX_PINS / 8;

/// `FUNCSEL` for the SPIs (Table 677, F1).
pub const FUNCSEL_SPI: u32 = 1;
/// `FUNCSEL` for the UARTs (F2).
pub const FUNCSEL_UART: u32 = 2;
/// `FUNCSEL` for the I2Cs (F3).
pub const FUNCSEL_I2C: u32 = 3;
/// `FUNCSEL` for the PWM slices (F4).
pub const FUNCSEL_PWM: u32 = 4;
/// `FUNCSEL` for the UARTs' second set of TX/RX pins (F11, `UART_AUX`).
pub const FUNCSEL_UART_AUX: u32 = 11;
/// `FUNCSEL` for the SIO.
pub const FUNCSEL_SIO: u32 = 5;

/// "No event": a bank with no waveform edge anybody is waiting for.
const NEVER: u64 = u64::MAX;

/// Which Bank 0 pins carry which peripheral signal: datasheet Table 677, as
/// arithmetic. Every function returns one bit per GPIO 0–47; a bank with
/// fewer pins simply never selects the rest.
pub mod table {
    /// A UART signal, in the order the pins of a group of four carry them.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum Uart {
        /// `UARTTXD`.
        Tx = 0,
        /// `UARTRXD`.
        Rx = 1,
        /// `nUARTCTS`.
        Cts = 2,
        /// `nUARTRTS`.
        Rts = 3,
    }

    /// An SPI signal, in the order the pins of a group of four carry them.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum Spi {
        /// `SSPRXD`.
        Rx = 0,
        /// `SSPFSS`, the frame output or (slave) input.
        Csn = 1,
        /// `SSPCLK`.
        Sck = 2,
        /// `SSPTXD`.
        Tx = 3,
    }

    fn collect(f: impl Fn(u32) -> bool) -> u64 {
        (0..48).filter(|&n| f(n)).fold(0, |m, n| m | (1u64 << n))
    }

    /// Which UART the pins of group `pin / 4` belong to: 0, 1, 1, 0, …
    fn uart_unit(pin: u32) -> u32 {
        (pin / 4).div_ceil(2) % 2
    }

    /// The pins on which F2 carries `signal` of UART `unit`.
    #[must_use]
    pub fn uart(unit: u32, signal: Uart) -> u64 {
        collect(|n| uart_unit(n) == unit && n % 4 == signal as u32)
    }

    /// The pins on which F11 (`UART_AUX`) carries `signal` of UART `unit`:
    /// TX where F2 has CTS, RX where it has RTS. Nothing for the other two.
    #[must_use]
    pub fn uart_aux(unit: u32, signal: Uart) -> u64 {
        match signal {
            Uart::Tx => uart(unit, Uart::Cts),
            Uart::Rx => uart(unit, Uart::Rts),
            _ => 0,
        }
    }

    /// On the QSPI bank (Table 679: DP, DM, SCLK, SS, SD0–SD3), the pins
    /// on which F2 carries `signal` of UART `unit`: the user bank's pattern
    /// with the two UARTs the other way round — UART1 on the first four.
    #[must_use]
    pub fn qspi_uart(unit: u32, signal: Uart) -> u64 {
        uart(1 - (unit & 1), signal) & 0xff
    }

    /// On the QSPI bank, the pins on which F11 carries `signal` of UART
    /// `unit`: TX on SCLK and SD2, RX on SS and SD3.
    #[must_use]
    pub fn qspi_uart_aux(unit: u32, signal: Uart) -> u64 {
        uart_aux(1 - (unit & 1), signal) & 0xff
    }

    /// The pins on which F1 carries `signal` of SPI `unit`.
    #[must_use]
    pub fn spi(unit: u32, signal: Spi) -> u64 {
        collect(|n| (n / 8) % 2 == unit && n % 4 == signal as u32)
    }

    /// The pins on which F3 carries SDA (`scl` false) or SCL of I2C `unit`.
    #[must_use]
    pub fn i2c(unit: u32, scl: bool) -> u64 {
        collect(|n| (n / 2) % 2 == unit && (n % 2 == 1) == scl)
    }

    /// The PWM slice F4 puts on `pin`; its channel is `pin % 2` (A, B).
    #[must_use]
    pub fn pwm_slice(pin: u32) -> u32 {
        if pin < 32 {
            (pin / 2) % 8
        } else {
            8 + ((pin - 32) / 2) % 4
        }
    }

    /// The pins on which F4 carries channel A (`b` false) or B of `slice`.
    #[must_use]
    pub fn pwm(slice: u32, b: bool) -> u64 {
        collect(|n| pwm_slice(n) == slice && (n % 2 == 1) == b)
    }
}
/// `FUNCSEL` at reset: no function.
pub const FUNCSEL_NULL: u32 = 0x1f;

/// `GPIOn_CTRL`'s implemented bits: `IRQOVER`, `INOVER`, `OEOVER`, `OUTOVER`,
/// `FUNCSEL`.
const CTRL_MASK: u32 = 0x3003_f01f;
const CTRL_OUTOVER_LSB: u32 = 12;
const CTRL_OEOVER_LSB: u32 = 14;
const CTRL_INOVER_LSB: u32 = 16;
const CTRL_IRQOVER_LSB: u32 = 28;

const STATUS_OUTTOPAD: u32 = 1 << 9;
const STATUS_OETOPAD: u32 = 1 << 13;
const STATUS_INFROMPAD: u32 = 1 << 17;
const STATUS_IRQTOPROC: u32 = 1 << 26;

/// Pad control: pull-down enable.
pub const PAD_PDE: u32 = 1 << 2;
/// Pad control: pull-up enable.
pub const PAD_PUE: u32 = 1 << 3;
/// Pad control: input enable.
pub const PAD_IE: u32 = 1 << 6;
/// Pad control: output disable.
pub const PAD_OD: u32 = 1 << 7;
/// The third interrupt output of an IO block: the OR of its
/// `DORMANT_WAKE_INTS` registers, which is what restarts a dormant
/// oscillator (datasheet §6.5.3.1). Wired to `rp.xosc`'s and `rp.rosc`'s
/// `wake`.
pub const DORMANT_WAKE_PIN: &str = "dormant_wake";

/// Pad control: isolation.
pub const PAD_ISO: u32 = 1 << 8;
/// Pad control: every implemented bit.
pub const PAD_MASK: u32 = 0x1ff;

/// A Bank 0 pad at reset: isolated, input disabled, 4 mA, pulled down,
/// Schmitt trigger on (`PADS_BANK0_GPIO0_RESET`).
pub const PAD_RESET_BANK0: u16 = 0x116;

/// The QSPI bank's pads at reset, in IO_QSPI pin order: USB DP and DM (which
/// have no pad control register: input always enabled, never isolated), then
/// SCLK, SS, SD0–SD3. §9.3: "SCK, SD0 and SD1 are pull-down, but SD2, SD3 and
/// CSn are pull-up", all with the input enabled.
pub const PAD_RESET_QSPI: [u16; 8] = [0x040, 0x040, 0x156, 0x15a, 0x156, 0x156, 0x15a, 0x15a];

// The isolation latch, one byte per pin. The pulls and the input enable keep
// their pad-register positions.
const L_OE: u8 = 1 << 0;
const L_OUT: u8 = 1 << 1;
const L_PDE: u8 = PAD_PDE as u8;
const L_PUE: u8 = PAD_PUE as u8;
const L_IE: u8 = PAD_IE as u8;
const L_PAD: u8 = L_PDE | L_PUE | L_IE;

/// Where the interrupt registers start in both IO blocks.
const IRQ_BASE: u64 = 0x200;

/// How one IO block's register file is laid out. Both follow one plan:
/// `STATUS`/`CTRL` pairs from zero; then from `0x200` the IRQ summaries
/// (per destination: Secure words, then Non-secure words), `INTR`, and per
/// destination `INTE`, `INTF`, `INTS`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Shape {
    /// The region's name.
    pub name: &'static str,
    /// How many `STATUS`/`CTRL` pairs the block decodes.
    pub decoded: usize,
    /// How many 32-bit words one IRQ summary is.
    pub summary_words: usize,
    /// How many words `INTR` (and each `INTE`/`INTF`/`INTS`) is.
    pub groups: usize,
}

impl Shape {
    /// `IO_BANK0`: 48 pins, two-word summaries, six `INTR` words.
    pub const BANK0: Shape = Shape {
        name: "io_bank0",
        decoded: 48,
        summary_words: 2,
        groups: 6,
    };
    /// `IO_QSPI`: 8 pins, one word of everything.
    pub const QSPI: Shape = Shape {
        name: "io_qspi",
        decoded: 8,
        summary_words: 1,
        groups: 1,
    };
}

/// Which of the SIO's two per-pin words a write is to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SioWord {
    /// `GPIO_OUT`: the level.
    Out,
    /// `GPIO_OE`: the output enable.
    Oe,
}

/// One peripheral function's outputs to the mux: the level and the output
/// enable it presents on each pin, and which pins currently select it. See
/// the module documentation, "Peripheral functions".
#[derive(Debug)]
pub struct PinFunction {
    funcsel: u32,
    out: AtomicU64,
    oe: AtomicU64,
    selected: AtomicU64,
    carried: AtomicU64,
    listening: AtomicU64,
    watched: AtomicU64,
    live: AtomicU64,
}

impl PinFunction {
    fn new(funcsel: u32) -> PinFunction {
        PinFunction {
            funcsel,
            out: AtomicU64::new(0),
            oe: AtomicU64::new(0),
            selected: AtomicU64::new(0),
            carried: AtomicU64::new(0),
            listening: AtomicU64::new(0),
            watched: AtomicU64::new(0),
            live: AtomicU64::new(0),
        }
    }

    /// The selecting pins whose pad passes this function's output on as it
    /// is: not isolated, output not disabled, `OEOVER` not turning the stage
    /// off and `OUTOVER` not replacing or inverting the level. A peripheral
    /// whose signal is on none of these is not connected to anything.
    /// Lock-free.
    #[inline]
    #[must_use]
    pub fn carried(&self) -> u64 {
        self.carried.load(Ordering::Acquire)
    }

    /// The selecting pins whose input buffer is enabled: the ones a
    /// peripheral input of this function is the OR of (§9.4). Lock-free.
    #[inline]
    #[must_use]
    pub fn listening(&self) -> u64 {
        self.listening.load(Ordering::Acquire)
    }

    /// The selecting pins somebody observes edge by edge — a wire is
    /// connected, a GPIO interrupt is enabled, a [`PinClient`] samples them
    /// ([`PinClient::observed`]). Only on these is a waveform worth an event
    /// per edge. Lock-free.
    #[inline]
    #[must_use]
    pub fn watched(&self) -> u64 {
        self.watched.load(Ordering::Acquire)
    }

    /// The `FUNCSEL` value that routes this function to a pin.
    #[must_use]
    pub fn funcsel(&self) -> u32 {
        self.funcsel
    }

    /// One bit per pin whose `GPIOn_CTRL.FUNCSEL` names this function: the
    /// pins on which a change of its output is visible. Lock-free.
    #[inline]
    #[must_use]
    pub fn selected(&self) -> u64 {
        self.selected.load(Ordering::Acquire)
    }

    /// The output levels and output enables last driven, one bit per pin.
    #[must_use]
    pub fn levels(&self) -> (u64, u64) {
        (
            self.out.load(Ordering::Acquire),
            self.oe.load(Ordering::Acquire),
        )
    }
}

/// What a peripheral that watches the pins is told. See the module
/// documentation, "Peripheral functions". Every method is called with no
/// lock of the bank's held.
pub trait PinClient: fmt::Debug + Send + Sync {
    /// An input in the client's mask changed level. `inputs` is every pin's
    /// input after `INOVER` and `changed` the pins that differ from the
    /// last sample; a client that can be re-entered from its own drive
    /// should prefer [`PinBank::inputs_now`] to `inputs`, which may be older.
    fn inputs_changed(&self, inputs: u64, changed: u64);

    /// A `GPIOn_CTRL` is about to be written: bring every function output
    /// up to date, because the mux may be about to switch it through.
    fn before_mux_change(&self) {}

    /// The write, or a reset, has happened: [`PinFunction::selected`] is
    /// current again. Also called, on its own, after a pad write that
    /// changed what a function is connected to
    /// ([`PinFunction::carried`], [`PinFunction::listening`]).
    fn after_mux_change(&self) {}

    /// What `rp.accessctrl` says Non-secure code reaches has changed: the
    /// pins granted to it ([`PinBank::ns_mask`]) or which peripherals it may
    /// reach ([`PinBank::ns_reachable`]). For a client the §10.6.2.2 side
    /// effects apply to — a PIO block.
    fn security_changed(&self) {}

    /// The pins this client samples on its own clock, whose every edge it
    /// therefore has to be told of when it happens: one bit per pin. Must
    /// take no lock that the client holds while calling the bank; a client
    /// whose answer changes says so with [`PinBank::observation_changed`].
    fn observed(&self) -> u64 {
        0
    }
}

/// A peripheral whose output on the pins is a function of time: a PWM
/// slice's compare outputs, a UART's shift register. See the module
/// documentation, "Waveforms".
pub trait PinWave: fmt::Debug + Send + Sync {
    /// Present, with [`PinBank::present`], the level each of `pins` has at
    /// `tick` of the bank's clock, and say when the earliest of them next
    /// changes — `None` if none will until the source says otherwise
    /// ([`PinBank::wave_changed`]). Pins outside `pins` are left as they
    /// are. Called with no lock of the bank's held.
    fn wave(&self, tick: u64, pins: u64) -> Option<u64>;

    /// [`PinWave::wave`], with the next change of any pin in `pins`
    /// whether somebody observes it or not: what the bank asks when it
    /// works out the edges a waveform nobody observes made
    /// ([`PinBank::settle_lazy`]). A source whose `wave` already answers
    /// for every pin asked about need not provide it.
    fn wave_any(&self, tick: u64, pins: u64) -> Option<u64> {
        self.wave(tick, pins)
    }
}

/// One registered [`PinClient`] and the inputs it watches.
#[derive(Debug, Clone)]
struct Watch {
    client: Weak<dyn PinClient>,
    mask: u64,
}

/// Apply a two-bit override field to a signal: pass, invert, force low, force
/// high.
#[inline]
fn over(field: u32, signal: bool) -> bool {
    match field & 3 {
        0 => signal,
        1 => !signal,
        2 => false,
        _ => true,
    }
}

/// Everything a snapshot carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrl: [u32; MAX_PINS],
    pad: [u16; MAX_PINS],
    latch: [u8; MAX_PINS],
    sio_out: u64,
    sio_oe: u64,
    /// The level at each pad, as last sampled: what the bus keeper holds.
    pad_levels: u64,
    /// `INFROMPAD`: the pad level gated by the input enable.
    in_pad: u64,
    /// The input after `INOVER`: what the SIO's `GPIO_IN` reads.
    to_peri: u64,
    /// The input after `IRQOVER`: what the level and edge detectors watch,
    /// and so the level an edge is an edge *from*.
    irq_levels: u64,
    edge_low: u64,
    edge_high: u64,
    inte: [[u32; MAX_GROUPS]; 3],
    intf: [[u32; MAX_GROUPS]; 3],
    /// The tick up to which the edges of waveforms nobody observes have
    /// been latched into `edge_low`/`edge_high` ([`PinBank::settle_lazy`]).
    lazy_at: u64,
}

impl State {
    fn power_on(pad_reset: &[u16; MAX_PINS]) -> State {
        let mut latch = [0u8; MAX_PINS];
        for (latch, pad) in latch.iter_mut().zip(pad_reset) {
            // §9.7: "The latches reset to the reset value of the signal being
            // isolated", and the mux at reset presents no output.
            *latch = (*pad as u8) & L_PAD;
        }
        State {
            ctrl: [FUNCSEL_NULL; MAX_PINS],
            pad: *pad_reset,
            latch,
            sio_out: 0,
            sio_oe: 0,
            pad_levels: 0,
            in_pad: 0,
            to_peri: 0,
            irq_levels: 0,
            edge_low: 0,
            edge_high: 0,
            inte: [[0; MAX_GROUPS]; 3],
            intf: [[0; MAX_GROUPS]; 3],
            lazy_at: 0,
        }
    }

    /// The output level and output enable the mux presents to pad `n`, after
    /// the overrides.
    ///
    /// **The seam for peripheral functions.** The SIO's function is the
    /// bank's own; any other is routed when a device has claimed it
    /// (`ports`), and presents an idle peripheral otherwise.
    fn mux(&self, n: usize, ports: &[Arc<PinFunction>]) -> (bool, bool) {
        let ctrl = self.ctrl[n];
        let bit = 1u64 << n;
        let funcsel = ctrl & 0x1f;
        let (out, oe) = if funcsel == FUNCSEL_SIO {
            (self.sio_out & bit != 0, self.sio_oe & bit != 0)
        } else if let Some(port) = ports.iter().find(|p| p.funcsel == funcsel) {
            let (out, oe) = port.levels();
            (out & bit != 0, oe & bit != 0)
        } else {
            (false, false)
        };
        (
            over(ctrl >> CTRL_OUTOVER_LSB, out),
            over(ctrl >> CTRL_OEOVER_LSB, oe),
        )
    }

    /// Let every transparent latch follow what the core presents.
    fn update_latches(&mut self, pins: usize, ports: &[Arc<PinFunction>]) {
        for n in 0..pins {
            let pad = u32::from(self.pad[n]);
            if pad & PAD_ISO != 0 {
                continue;
            }
            let (out, oe) = self.mux(n, ports);
            let mut latch = (pad as u8) & L_PAD;
            if oe && pad & PAD_OD == 0 {
                latch |= L_OE;
            }
            if out {
                latch |= L_OUT;
            }
            self.latch[n] = latch;
        }
    }

    /// Pin `n`'s input as the peripherals (after `INOVER`) and the
    /// interrupt logic (after `IRQOVER`) would see it with what the
    /// functions present now, committing nothing: for a pin with no wire on
    /// it, held at `held` from outside or not, with a board's pull-up or
    /// not. The same path as [`State::update_latches`] and
    /// [`PinBank::refresh`]'s sample, for one pin.
    fn input_of(
        &self,
        n: usize,
        ports: &[Arc<PinFunction>],
        held: Option<bool>,
        pulled_up: bool,
    ) -> (bool, bool) {
        let pad = u32::from(self.pad[n]);
        let latch = if pad & PAD_ISO != 0 {
            self.latch[n]
        } else {
            let (out, oe) = self.mux(n, ports);
            let mut latch = (pad as u8) & L_PAD;
            if oe && pad & PAD_OD == 0 {
                latch |= L_OE;
            }
            if out {
                latch |= L_OUT;
            }
            latch
        };
        let level = if latch & L_OE != 0 {
            latch & L_OUT != 0
        } else if let Some(level) = held {
            level
        } else if pulled_up {
            true
        } else {
            match (latch & L_PUE != 0, latch & L_PDE != 0) {
                (true, false) => true,
                (true, true) => self.pad_levels & (1 << n) != 0,
                _ => false,
            }
        };
        let input = level && latch & L_IE != 0;
        let ctrl = self.ctrl[n];
        (
            over(ctrl >> CTRL_INOVER_LSB, input),
            over(ctrl >> CTRL_IRQOVER_LSB, input),
        )
    }

    /// What pad `n` presents to its net.
    fn drive(&self, n: usize, held: Option<bool>, board_pull_up: bool) -> Drive {
        let latch = self.latch[n];
        if latch & L_OE != 0 {
            return Drive::strong(Level::from_bool(latch & L_OUT != 0));
        }
        if let Some(level) = held {
            return Drive::strong(Level::from_bool(level));
        }
        if board_pull_up {
            // A few kilohms to the rail against a pad's tens.
            return Drive::WeakHigh;
        }
        match (latch & L_PUE != 0, latch & L_PDE != 0) {
            (true, false) => Drive::WeakHigh,
            (false, true) => Drive::WeakLow,
            // §9.6.1, the bus keeper: pulled to wherever the pin already is.
            (true, true) => Drive::weak(Level::from_bool(self.pad_levels & (1 << n) != 0)),
            (false, false) => Drive::HiZ,
        }
    }

    /// One `INTR` word: for each of its eight pins, level low, level high,
    /// edge low, edge high.
    fn intr(&self, group: usize, pins: usize) -> u32 {
        let mut word = 0u32;
        for k in 0..8 {
            let n = group * 8 + k;
            if n >= pins {
                break;
            }
            let bit = 1u64 << n;
            let high = self.irq_levels & bit != 0;
            let mut events = if high { 0b0010 } else { 0b0001 };
            if self.edge_low & bit != 0 {
                events |= 0b0100;
            }
            if self.edge_high & bit != 0 {
                events |= 0b1000;
            }
            word |= events << (k * 4);
        }
        word
    }

    fn ints(&self, dest: usize, group: usize, pins: usize) -> u32 {
        (self.intr(group, pins) & self.inte[dest][group]) | self.intf[dest][group]
    }

    /// One bit per pin with anything pending for `dest`.
    fn summary(&self, dest: usize, groups: usize, pins: usize) -> u64 {
        let mut pending = 0u64;
        for group in 0..groups {
            let ints = self.ints(dest, group, pins);
            for k in 0..8 {
                if ints >> (k * 4) & 0xf != 0 {
                    pending |= 1 << (group * 8 + k);
                }
            }
        }
        pending
    }

    /// The interrupt outputs, in [`IRQ_OUTPUTS`] order: processor 0,
    /// processor 1 and dormant wake for the pins Secure code has, then
    /// processor 0 and 1 for the pins granted to Non-secure code (`ns`):
    /// "Interrupts for this GPIO are routed to the Non-secure GPIO
    /// interrupts, `IO_IRQ_BANK0_NS` and `IO_IRQ_QSPI_NS`, rather than the
    /// default Secure interrupts" (§10.6.1). Dormant wake is one signal.
    fn irq_lines(&self, groups: usize, pins: usize, ns: u64) -> [bool; IRQ_OUTPUTS] {
        let s0 = self.summary(0, groups, pins);
        let s1 = self.summary(1, groups, pins);
        [
            s0 & !ns != 0,
            s1 & !ns != 0,
            (0..groups).any(|g| self.ints(2, g, pins) != 0),
            s0 & ns != 0,
            s1 & ns != 0,
        ]
    }
}

/// The state and what was last driven outward, under one lock.
#[derive(Debug)]
struct Inner {
    state: State,
    /// What each pin's wire was last told. Derived; never saved.
    driven: [Drive; MAX_PINS],
    /// Pins whose wire must be told again whatever `driven` says: freshly
    /// connected, or announced.
    dirty: u64,
    /// What each interrupt output was last told; `None` forces a drive.
    irq_driven: [Option<bool>; IRQ_OUTPUTS],
    /// The peripheral functions devices have claimed. Their words are those
    /// devices' outputs, so this is not guest state of the bank's.
    ports: Vec<Arc<PinFunction>>,
}

impl Inner {
    /// Tell every claimed function which pins select it, which of those
    /// carry its output and its input, and which are `observed`. Returns the
    /// pins a live waveform is on that nobody observes: the ones a read has
    /// to ask after.
    fn reselect(&self, pins: usize, observed: u64) -> u64 {
        let mut lazy = 0u64;
        for port in &self.ports {
            let (mut selected, mut carried, mut listening) = (0u64, 0u64, 0u64);
            for (n, ctrl) in self.state.ctrl.iter().enumerate().take(pins) {
                if ctrl & 0x1f != port.funcsel {
                    continue;
                }
                let bit = 1u64 << n;
                let pad = u32::from(self.state.pad[n]);
                selected |= bit;
                let outover = (ctrl >> CTRL_OUTOVER_LSB) & 3;
                let oeover = (ctrl >> CTRL_OEOVER_LSB) & 3;
                if outover == 0 && matches!(oeover, 0 | 3) && pad & (PAD_ISO | PAD_OD) == 0 {
                    carried |= bit;
                }
                if pad & PAD_IE != 0 {
                    listening |= bit;
                }
            }
            port.selected.store(selected, Ordering::Release);
            port.carried.store(carried, Ordering::Release);
            port.listening.store(listening, Ordering::Release);
            port.watched.store(selected & observed, Ordering::Release);
            lazy |= port.live.load(Ordering::Acquire) & selected & !observed;
        }
        lazy
    }

    /// One bit per pin with any interrupt enabled, for any destination.
    fn inte_any(&self, pins: usize) -> u64 {
        let mut mask = 0u64;
        for n in 0..pins {
            let (group, shift) = (n / 8, (n % 8) * 4);
            if self
                .state
                .inte
                .iter()
                .any(|d| (d[group] >> shift) & 0xf != 0)
            {
                mask |= 1 << n;
            }
        }
        mask
    }
}

/// What is arriving on the pins from outside the chip. **Not guest state**:
/// each is another device's output, and it will drive it again.
#[derive(Debug, Default)]
struct Outside {
    /// Pins a wire runs *into*.
    wired: AtomicU64,
    /// The level those wires deliver.
    level: AtomicU64,
    /// Pins an embedder holds with [`PinBank::set_external`].
    held: AtomicU64,
    /// The level it holds them at.
    held_level: AtomicU64,
    /// Pins a board's pull-up resistor is on
    /// ([`PinBank::set_board_pull_ups`]).
    pulled_up: AtomicU64,
}

/// How many interrupt outputs a bank has: `irq0`, `irq1`, `dormant_wake`,
/// `irq_ns0`, `irq_ns1`.
const IRQ_OUTPUTS: usize = 5;

/// One bank of pins: pads, mux, isolation latches and interrupt logic. See
/// the module documentation.
pub struct PinBank {
    shape: Shape,
    pins: usize,
    pad_reset: [u16; MAX_PINS],
    inner: Mutex<Inner>,
    /// The pins' wires, at [`LockRank::WIRE`]. Never held across a drive.
    out: Mutex<Vec<Option<WireSource>>>,
    /// One bit per pin whose wire is a net that resolves itself.
    resolved: AtomicU64,
    /// `irq0`, `irq1`, `dormant_wake`, `irq_ns0`, `irq_ns1`.
    irq: Mutex<[Option<WireSource>; IRQ_OUTPUTS]>,
    /// The pins `ACCESSCTRL.GPIO_NSMASK0/1` grant to Non-secure code, in
    /// this bank's pin order ([`PinBank::set_security`]). Derived: the
    /// registers are ACCESSCTRL's, which pushes them here.
    ns_mask: AtomicU64,
    /// The requester `FORCE_CORE_NS` makes Non-secure, or
    /// [`RequesterId::ANONYMOUS`].
    forced: AtomicU32,
    /// Per pin, one bit per `FUNCSEL` value whose peripheral Non-secure
    /// code may not reach ([`PinBank::set_ns_functions`]). Derived, like
    /// `ns_mask`.
    ns_denied: [AtomicU32; MAX_PINS],
    /// `rp.accessctrl` has said which functions those are: there is a
    /// Non-secure world to be reachable from ([`PinBank::ns_reachable`]).
    ns_known: AtomicBool,
    outside: Outside,
    /// The peripherals watching the pins. Cloned out before any is called.
    watches: Mutex<Vec<Watch>>,
    /// The IO block's `RESETS` line. The pads' line is `rp.pads`' own.
    io_reset: ResetInput,
    /// Set from [`PinBank::load`] to [`PinBank::after_load`]: the pins are
    /// not sampled while the machine around the bank is being restored. See
    /// [`PinBank::load`].
    restoring: AtomicBool,
    /// The peripherals whose outputs are waveforms. Cloned out before any
    /// is called.
    waves: Mutex<Vec<Weak<dyn PinWave>>>,
    /// One bit per pin somebody observes edge by edge
    /// ([`PinFunction::watched`]).
    observed: AtomicU64,
    /// One bit per pin a live waveform is on that nobody observes.
    lazy_pins: AtomicU64,
    /// Where the bank stands in its clock domain, and the next waveform edge
    /// on an observed pin: the lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// Whether a machine put the bank on a clock ([`IoBank`]'s `bind`).
    timed: AtomicBool,
    /// [`PinBank::rewave`] is running, and was asked for again meanwhile.
    rewaving: AtomicBool,
    rewave_again: AtomicBool,
    /// The latest instant a register write said it happened at
    /// ([`PinBank::mark`]). Derived; never saved.
    mark: AtomicU64,
}

impl fmt::Debug for PinBank {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("PinBank");
        s.field("shape", &self.shape).field("pins", &self.pins);
        match self.inner.try_lock() {
            Some(inner) => s.field("state", &inner.state).finish(),
            None => s.field("state", &"<in use>").finish(),
        }
    }
}

impl PinBank {
    /// A bank of `pins` real pins (the rest of `shape.decoded` are register
    /// storage with no pad behind them), each pad at its `pad_reset` value.
    #[must_use]
    pub fn new(shape: Shape, pins: usize, pad_reset: &[u16]) -> Arc<PinBank> {
        let pins = pins.min(shape.decoded).min(MAX_PINS);
        let mut resets = [0u16; MAX_PINS];
        for (slot, value) in resets.iter_mut().zip(pad_reset) {
            *slot = *value & PAD_MASK as u16;
        }
        let bank = Arc::new(PinBank {
            shape,
            pins,
            pad_reset: resets,
            inner: Mutex::with_rank(
                LockRank::DEVICE,
                Inner {
                    state: State::power_on(&resets),
                    driven: [Drive::HiZ; MAX_PINS],
                    dirty: u64::MAX,
                    irq_driven: [None; IRQ_OUTPUTS],
                    ports: Vec::new(),
                },
            ),
            out: Mutex::with_rank(LockRank::WIRE, (0..MAX_PINS).map(|_| None).collect()),
            resolved: AtomicU64::new(0),
            irq: Mutex::with_rank(LockRank::LEAF, [const { None }; IRQ_OUTPUTS]),
            ns_mask: AtomicU64::new(0),
            forced: AtomicU32::new(RequesterId::ANONYMOUS.0),
            ns_denied: [const { AtomicU32::new(0) }; MAX_PINS],
            ns_known: AtomicBool::new(false),
            outside: Outside::default(),
            watches: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            io_reset: ResetInput::new(),
            restoring: AtomicBool::new(false),
            waves: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            observed: AtomicU64::new(0),
            lazy_pins: AtomicU64::new(0),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: LazyLink::new(),
            timed: AtomicBool::new(false),
            rewaving: AtomicBool::new(false),
            rewave_again: AtomicBool::new(false),
            mark: AtomicU64::new(0),
        });
        // So a pin reads its pull from the first access: QSPI CSn is high at
        // power-on, and nothing has made an edge of it.
        bank.refresh(false);
        bank
    }

    /// `IO_BANK0`'s bank with `pins` user GPIOs: 30 on an RP2350A.
    #[must_use]
    pub fn bank0(pins: usize) -> Arc<PinBank> {
        PinBank::new(Shape::BANK0, pins, &[PAD_RESET_BANK0; MAX_PINS])
    }

    /// `IO_QSPI`'s bank: USB DP and DM, then QSPI SCLK, SS and SD0–SD3.
    #[must_use]
    pub fn qspi() -> Arc<PinBank> {
        PinBank::new(Shape::QSPI, 8, &PAD_RESET_QSPI)
    }

    /// How many pins have a pad behind them.
    #[must_use]
    pub fn pins(&self) -> usize {
        self.pins
    }

    /// The register layout this bank answers with.
    #[must_use]
    pub fn shape(&self) -> Shape {
        self.shape
    }

    // -- the Non-secure view (§10.6.1) ------------------------------------

    /// Grant the pins in `ns_mask` (this bank's pin order) to Non-secure
    /// code, and say which master, if any, `FORCE_CORE_NS` makes Non-secure.
    /// What `rp.accessctrl` does whenever `GPIO_NSMASK0/1` or
    /// `FORCE_CORE_NS` move. The interrupt outputs follow at once.
    pub fn set_security(&self, ns_mask: u64, forced: RequesterId) {
        let old = self.ns_mask.swap(ns_mask, Ordering::AcqRel);
        self.forced.store(forced.0, Ordering::Release);
        if old != ns_mask {
            self.drive_irqs();
            self.null_denied();
            self.security_moved();
        }
    }

    /// Tell every client that the Non-secure view moved.
    fn security_moved(&self) {
        for watch in self.watchers() {
            if let Some(client) = watch.client.upgrade() {
                client.security_changed();
            }
        }
    }

    /// Whether the peripheral `FUNCSEL` = `funcsel` selects is one
    /// Non-secure code may reach, as `rp.accessctrl` last said
    /// ([`PinBank::set_ns_functions`]) — for a function whose peripheral is
    /// the same on every pin, which pin 0's entry speaks for: a PIO block
    /// (6–8), the PWM (4). False on a bank no ACCESSCTRL has spoken to:
    /// without one there is no Non-secure code to reach anything.
    #[must_use]
    pub fn ns_reachable(&self, funcsel: u32) -> bool {
        self.ns_known.load(Ordering::Acquire)
            && self.ns_denied[0].load(Ordering::Acquire) >> (funcsel & 0x1f) & 1 == 0
    }

    /// Say, per pin, which `FUNCSEL` values select a peripheral that
    /// Non-secure code may not reach (bit `f` of `denied[n]`). On a pin
    /// granted to Non-secure code such a function "can not be selected ...
    /// Attempting to select such a peripheral will select the null function
    /// (0x1f) instead", and one already selected there is changed to it
    /// (§10.6.1, §10.6.2.2). What `rp.accessctrl` pushes whenever a bus
    /// access register moves.
    pub fn set_ns_functions(&self, denied: &[u32; MAX_PINS]) {
        let mut moved = !self.ns_known.swap(true, Ordering::AcqRel);
        for (slot, value) in self.ns_denied.iter().zip(denied) {
            moved |= slot.swap(*value, Ordering::AcqRel) != *value;
        }
        if moved {
            self.null_denied();
            self.security_moved();
        }
    }

    /// `ctrl` with the null function in place of one Non-secure pin `n` may
    /// not select.
    fn allowed_ctrl(&self, n: usize, ctrl: u32) -> u32 {
        let denied = self.ns_denied[n].load(Ordering::Acquire);
        if self.ns_mask() >> n & 1 != 0 && denied >> (ctrl & 0x1f) & 1 != 0 {
            (ctrl & !0x1f) | FUNCSEL_NULL
        } else {
            ctrl
        }
    }

    /// Move every Non-secure pin whose function it may not have to the null
    /// function, as a `CTRL` write would.
    fn null_denied(&self) {
        let pending = {
            let inner = self.inner.lock();
            (0..self.shape.decoded).any(|n| {
                let ctrl = inner.state.ctrl[n];
                self.allowed_ctrl(n, ctrl) != ctrl
            })
        };
        if pending {
            self.change_mux(|bank, ctrl| {
                for (n, word) in ctrl.iter_mut().enumerate().take(bank.shape.decoded) {
                    *word = bank.allowed_ctrl(n, *word);
                }
            });
        }
    }

    /// Change the function mux with `f`, and everything that follows from
    /// it: whoever drives a pin catches up first and hears of it after, the
    /// pins are recomputed, a waveform switched through or away is placed.
    fn change_mux(&self, f: impl FnOnce(&PinBank, &mut [u32; MAX_PINS])) {
        let watchers = self.watchers();
        for watch in &watchers {
            if let Some(client) = watch.client.upgrade() {
                client.before_mux_change();
            }
        }
        {
            let mut inner = self.inner.lock();
            f(self, &mut inner.state.ctrl);
            self.reselect(&inner);
        }
        self.refresh(true);
        for watch in &watchers {
            if let Some(client) = watch.client.upgrade() {
                client.after_mux_change();
            }
        }
        // A waveform the mux has just switched through, or away.
        self.rewave(Some(true));
    }

    /// The pins granted to Non-secure code.
    #[inline]
    #[must_use]
    pub fn ns_mask(&self) -> u64 {
        self.ns_mask.load(Ordering::Acquire)
    }

    /// Whether an access with these attributes is a Non-secure one to this
    /// chip: made in Non-secure state (on RISC-V, U-mode), or by the core
    /// `FORCE_CORE_NS` makes Non-secure. A debugger is judged by the
    /// security attribute it presents (§3.1.1, "Debug access").
    #[inline]
    #[must_use]
    pub fn non_secure(&self, attrs: MemAttrs) -> bool {
        if !attrs.secure {
            return true;
        }
        let forced = self.forced.load(Ordering::Relaxed);
        !attrs.debug && forced != RequesterId::ANONYMOUS.0 && attrs.requester.0 == forced
    }

    /// The pins an access with these attributes may see and change: every
    /// one for Secure code, the granted ones for Non-secure.
    #[inline]
    #[must_use]
    pub fn visible(&self, attrs: MemAttrs) -> u64 {
        if self.non_secure(attrs) {
            self.ns_mask()
        } else {
            u64::MAX
        }
    }

    /// Recompute and drive the interrupt outputs alone, with no lock held:
    /// what moving a pin between the Secure and the Non-secure lines needs.
    fn drive_irqs(&self) {
        if self.restoring.load(Ordering::Acquire) {
            return;
        }
        let mut todo = [None; IRQ_OUTPUTS];
        {
            let mut inner = self.inner.lock();
            let lines = inner
                .state
                .irq_lines(self.shape.groups, self.pins, self.ns_mask());
            for (i, line) in lines.into_iter().enumerate() {
                if inner.irq_driven[i] != Some(line) {
                    inner.irq_driven[i] = Some(line);
                    todo[i] = Some(line);
                }
            }
        }
        if todo.iter().any(Option::is_some) {
            let irq = self.irq.lock().clone();
            for (source, line) in irq.iter().zip(todo) {
                if let (Some(source), Some(line)) = (source, line) {
                    source.set(Level::from_bool(line));
                }
            }
        }
    }

    fn pin_mask(&self) -> u64 {
        if self.pins >= 64 {
            u64::MAX
        } else {
            (1u64 << self.pins) - 1
        }
    }

    // -- propagation -------------------------------------------------------

    /// Recompute every pad and tell the wires, then sample the pins.
    ///
    /// Called with **no lock held**, after any change to what a pin presents.
    /// `detect` says whether a level that moved is an edge: it is, except
    /// when the state itself was just replaced (construction, reset).
    pub fn refresh(&self, detect: bool) {
        let held = self.outside.held.load(Ordering::Acquire);
        let held_level = self.outside.held_level.load(Ordering::Acquire);
        let pulled_up = self.outside.pulled_up.load(Ordering::Acquire);
        let (changed, drives) = {
            let mut guard = self.inner.lock();
            let inner = &mut *guard;
            inner.state.update_latches(self.pins, &inner.ports);
            let mut changed = core::mem::take(&mut inner.dirty) & self.pin_mask();
            for n in 0..self.pins {
                let bit = 1u64 << n;
                let hand = (held & bit != 0).then_some(held_level & bit != 0);
                let drive = inner.state.drive(n, hand, pulled_up & bit != 0);
                if drive != inner.driven[n] {
                    inner.driven[n] = drive;
                    changed |= bit;
                }
            }
            (changed, inner.driven)
        };
        if changed != 0 {
            let sources: Vec<(usize, WireSource)> = {
                let out = self.out.lock();
                (0..self.pins)
                    .filter(|n| changed & (1 << n) != 0)
                    .filter_map(|n| out[n].clone().map(|s| (n, s)))
                    .collect()
            };
            for (n, source) in sources {
                source.drive(drives[n]);
            }
        }
        self.sample(detect);
    }

    /// Read the pins back, latch any edge, and drive the interrupt outputs.
    /// Called with no lock held.
    fn sample(&self, detect: bool) {
        if self.restoring.load(Ordering::Acquire) {
            // What is on the pins is not yet the restored machine's
            // (`PinBank::load`).
            return;
        }
        // The nets first, and outside the state lock: a net's level is its
        // drivers' atomics, so nothing is called outward here.
        let resolved = self.resolved.load(Ordering::Acquire);
        let mut net = 0u64;
        if resolved != 0 {
            let out = self.out.lock();
            for n in 0..self.pins {
                if resolved & (1 << n) != 0
                    && let Some(source) = &out[n]
                    && source.net_level().is_high()
                {
                    net |= 1 << n;
                }
            }
        }
        let held = self.outside.held.load(Ordering::Acquire);
        let held_level = self.outside.held_level.load(Ordering::Acquire);
        let wired = self.outside.wired.load(Ordering::Acquire);
        let wire_level = self.outside.level.load(Ordering::Acquire);
        let pulled_up = self.outside.pulled_up.load(Ordering::Acquire);

        let mut todo: [Option<bool>; IRQ_OUTPUTS] = [None; IRQ_OUTPUTS];
        let (inputs, moved) = {
            let mut inner = self.inner.lock();
            let state = &mut inner.state;
            let before = state.to_peri;
            for n in 0..self.pins {
                let bit = 1u64 << n;
                let latch = state.latch[n];
                let level = if resolved & bit != 0 {
                    net & bit != 0
                } else if latch & L_OE != 0 {
                    latch & L_OUT != 0
                } else if held & bit != 0 {
                    held_level & bit != 0
                } else if wired & bit != 0 {
                    wire_level & bit != 0
                } else if pulled_up & bit != 0 {
                    true
                } else {
                    match (latch & L_PUE != 0, latch & L_PDE != 0) {
                        (true, false) => true,
                        (true, true) => state.pad_levels & bit != 0,
                        _ => false,
                    }
                };
                let input = level && latch & L_IE != 0;
                let ctrl = state.ctrl[n];
                let peri = over(ctrl >> CTRL_INOVER_LSB, input);
                let irq = over(ctrl >> CTRL_IRQOVER_LSB, input);
                if detect && irq != (state.irq_levels & bit != 0) {
                    if irq {
                        state.edge_high |= bit;
                    } else {
                        state.edge_low |= bit;
                    }
                }
                let put = |word: &mut u64, on: bool| {
                    if on {
                        *word |= bit;
                    } else {
                        *word &= !bit;
                    }
                };
                put(&mut state.pad_levels, level);
                put(&mut state.in_pad, input);
                put(&mut state.to_peri, peri);
                put(&mut state.irq_levels, irq);
            }
            let lines = inner
                .state
                .irq_lines(self.shape.groups, self.pins, self.ns_mask());
            for (cpu, line) in lines.into_iter().enumerate() {
                if inner.irq_driven[cpu] != Some(line) {
                    inner.irq_driven[cpu] = Some(line);
                    todo[cpu] = Some(line);
                }
            }
            (inner.state.to_peri, inner.state.to_peri ^ before)
        };
        if todo.iter().any(Option::is_some) {
            let irq = self.irq.lock().clone();
            for (source, line) in irq.iter().zip(todo) {
                if let (Some(source), Some(line)) = (source, line) {
                    source.set(Level::from_bool(line));
                }
            }
        }
        if moved != 0 {
            for watch in self.watchers() {
                if watch.mask & moved != 0
                    && let Some(client) = watch.client.upgrade()
                {
                    client.inputs_changed(inputs, moved);
                }
            }
        }
    }

    // -- peripheral functions ----------------------------------------------

    /// The registered watchers, cloned out so that none is called under a
    /// lock. Almost always empty, and then this allocates nothing.
    fn watchers(&self) -> Vec<Watch> {
        self.watches.lock().clone()
    }

    /// The function `FUNCSEL` = `funcsel` routes to a pin, claimed on first
    /// use. Two devices that share a function number get the same handle and
    /// drive disjoint pins of it. `funcsel` 5 is the SIO's and is the bank's
    /// own: the handle returned for it is never consulted.
    #[must_use]
    pub fn function(&self, funcsel: u32) -> Arc<PinFunction> {
        let funcsel = funcsel & 0x1f;
        let mut inner = self.inner.lock();
        if let Some(port) = inner.ports.iter().find(|p| p.funcsel == funcsel) {
            return Arc::clone(port);
        }
        let port = Arc::new(PinFunction::new(funcsel));
        inner.ports.push(Arc::clone(&port));
        self.reselect(&inner);
        port
    }

    /// Present `out` and `oe` on the pins in `mask` of `function`: the level
    /// and the output enable the peripheral drives, before the overrides.
    ///
    /// Called with **no lock held**. Propagates to the pads and the wires
    /// only if a pin that selects the function changed.
    pub fn drive_function(&self, function: &PinFunction, mask: u64, out: u64, oe: u64) {
        let old_out = function.out.load(Ordering::Acquire);
        let old_oe = function.oe.load(Ordering::Acquire);
        let new_out = (old_out & !mask) | (out & mask);
        let new_oe = (old_oe & !mask) | (oe & mask);
        function.out.store(new_out, Ordering::Release);
        function.oe.store(new_oe, Ordering::Release);
        if ((old_out ^ new_out) | (old_oe ^ new_oe)) & function.selected() != 0 {
            self.refresh(true);
        }
    }

    /// Register `client` to be told when an input in `mask` changes level,
    /// and around every change of the function mux. The bank keeps it
    /// weakly.
    pub fn watch(&self, client: Weak<dyn PinClient>, mask: u64) {
        self.watches.lock().push(Watch { client, mask });
    }

    /// [`Inner::reselect`] with what is observed now, publishing the pins a
    /// read has to ask a waveform about. Called under the state lock.
    fn reselect(&self, inner: &Inner) {
        let lazy = inner.reselect(self.pins, self.observed.load(Ordering::Acquire));
        self.lazy_pins.store(lazy, Ordering::Release);
    }

    /// Work out again which pins are observed edge by edge — a wire is
    /// connected, an interrupt is enabled, a client samples them — and what
    /// follows from it for every function. Called with **no lock held**,
    /// after anything that could have changed one of the three.
    fn reobserve(&self) {
        let mut observed = 0u64;
        {
            let out = self.out.lock();
            for n in 0..self.pins {
                if out[n].is_some() {
                    observed |= 1 << n;
                }
            }
        }
        for watch in self.watchers() {
            if let Some(client) = watch.client.upgrade() {
                observed |= client.observed();
            }
        }
        let inner = self.inner.lock();
        observed = (observed | inner.inte_any(self.pins)) & self.pin_mask();
        self.observed.store(observed, Ordering::Release);
        self.reselect(&inner);
    }

    /// A client's [`PinClient::observed`] changed. Called with **no lock
    /// held**.
    pub fn observation_changed(&self) {
        self.reobserve();
        self.observed_now();
    }

    /// Register a waveform source. The bank keeps it weakly.
    pub fn wave_source(&self, source: Weak<dyn PinWave>) {
        self.waves.lock().push(source);
    }

    fn wave_sources(&self) -> Vec<Weak<dyn PinWave>> {
        self.waves.lock().clone()
    }

    /// Store `out` and `oe` on the pins in `mask` of `function` **without
    /// propagating**: what a [`PinWave`] calls from inside
    /// [`PinWave::wave`], where the bank propagates once every source has
    /// answered.
    pub fn present(&self, function: &PinFunction, mask: u64, out: u64, oe: u64) {
        let old_out = function.out.load(Ordering::Acquire);
        let old_oe = function.oe.load(Ordering::Acquire);
        function
            .out
            .store((old_out & !mask) | (out & mask), Ordering::Release);
        function
            .oe
            .store((old_oe & !mask) | (oe & mask), Ordering::Release);
    }

    /// Say on which pins in `mask` of `function` the output is currently a
    /// waveform — moving without anybody writing a register. A read of such
    /// a pin that nobody observes asks the source for its level at the
    /// instant of the read. Called with **no lock held**.
    pub fn set_live(&self, function: &PinFunction, mask: u64, live: u64) {
        let old = function.live.load(Ordering::Acquire);
        let new = (old & !mask) | (live & mask);
        if new != old {
            function.live.store(new, Ordering::Release);
            let inner = self.inner.lock();
            self.reselect(&inner);
        }
    }

    /// Where the processor whose accesses carry `requester` stands on the
    /// bank's clock, without moving the bank: the instant a register write
    /// that starts a waveform happens at. The bank's own position when
    /// nobody can say (no clock, an anonymous access).
    #[must_use]
    pub fn now(&self, requester: u32) -> u64 {
        let tick = self.tick.load(Ordering::Relaxed);
        match self.lazy.handle() {
            Some(handle) => handle.reader_tick(requester).max(tick),
            None => tick,
        }
    }

    /// Where the bank stands on its clock.
    #[must_use]
    pub fn tick(&self) -> u64 {
        self.tick.load(Ordering::Relaxed)
    }

    /// Note that a register write is being made at tick `at` of the bank's
    /// clock ([`PinBank::now`]), for whoever its effect on a pin reaches:
    /// a device told of a level through [`PinClient::inputs_changed`] has no
    /// other way to learn *when*, the bank itself standing where the round
    /// began. An I2C master waiting for a slave to let go of the clock
    /// counts its high time from here.
    pub fn mark(&self, at: u64) {
        self.mark.fetch_max(at, Ordering::Relaxed);
    }

    /// The latest instant anybody has said the pins were at: the bank's own
    /// position, or the last [`PinBank::mark`] if that is later. Never ahead
    /// of the processor that made the mark.
    #[must_use]
    pub fn latest(&self) -> u64 {
        self.tick
            .load(Ordering::Relaxed)
            .max(self.mark.load(Ordering::Relaxed))
    }

    /// Where the scheduler last published the bank's clock domain: the same
    /// instant as every other lazily advanced device's
    /// [`LazyHandle::present_tick`], which is what lets a waveform source on
    /// a different clock relate its ticks to the bank's. The bank's own
    /// position when it is on no clock.
    #[must_use]
    pub fn present_tick(&self) -> u64 {
        match self.lazy.handle() {
            Some(handle) => handle.present_tick(),
            None => self.tick.load(Ordering::Relaxed),
        }
    }

    /// The future of a waveform on a watched pin changed — a slice was
    /// reprogrammed, a character entered the shift register: catch the bank
    /// up, ask every source again and publish the next edge. Called with
    /// **no lock held**; cheap when nothing is watched.
    pub fn wave_changed(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        self.rewave(Some(true));
    }

    /// [`PinBank::wave_changed`] for a pin that has just become observed.
    fn observed_now(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        self.rewave(Some(false));
    }

    /// Ask every source for its watched pins' levels where the bank stands,
    /// propagate them — as edges (`Some(true)`), without latching any
    /// (`Some(false)`) or not at all (`None`) — and publish the next edge.
    ///
    /// *Without latching* is for the instant a pin starts being observed.
    /// Until then its level was only as fresh as the last read of it, and
    /// the step from that to the present is not an edge that happened now:
    /// pico-sdk clears a pin's stale events and then enables its interrupt,
    /// and must not be interrupted by the act of enabling.
    fn rewave(&self, refresh: Option<bool>) {
        if self.rewaving.swap(true, Ordering::AcqRel) {
            // Reached from inside itself — a level this drove came back
            // through a client: the pass under way goes round again.
            self.rewave_again.store(true, Ordering::Release);
            return;
        }
        loop {
            self.rewave_again.store(false, Ordering::Release);
            let tick = self.tick.load(Ordering::Relaxed);
            let observed = self.observed.load(Ordering::Acquire);
            let mut next = NEVER;
            if observed != 0 {
                for source in self.wave_sources() {
                    if let Some(source) = source.upgrade()
                        && let Some(at) = source.wave(tick, observed)
                    {
                        next = next.min(at.max(tick.saturating_add(1)));
                    }
                }
            }
            self.next_event.store(next, Ordering::Relaxed);
            if let Some(detect) = refresh
                && observed != 0
            {
                self.refresh(detect);
            }
            if !self.rewave_again.load(Ordering::Acquire) {
                break;
            }
        }
        self.rewaving.store(false, Ordering::Release);
    }

    /// Simulate to `tick` of the bank's clock: nothing happens between two
    /// waveform edges, so this is the edge that was due. Called with **no
    /// lock held**.
    pub fn advance_to(&self, tick: u64) {
        if tick <= self.tick.load(Ordering::Relaxed) {
            return;
        }
        self.tick.store(tick, Ordering::Relaxed);
        if self.next_event.load(Ordering::Relaxed) <= tick {
            self.rewave(Some(true));
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NEVER => None,
            at => Some(at),
        }
    }

    /// Every pin's input after its input enable and `INOVER`, as last
    /// sampled: what a peripheral function reads. Unlike
    /// [`PinBank::inputs`] this never samples, so it is safe from inside a
    /// [`PinClient`] hook.
    #[must_use]
    pub fn inputs_now(&self) -> u64 {
        self.inner.lock().state.to_peri
    }

    /// One bit per pin a live waveform is on that nobody observes: the
    /// pins whose level and edges are worked out only when asked for.
    /// Lock-free.
    #[inline]
    #[must_use]
    pub fn lazy_pins(&self) -> u64 {
        self.lazy_pins.load(Ordering::Acquire)
    }

    /// Latch into `INTR` every edge that a waveform on a pin nobody
    /// observes made up to tick `to` of the bank's clock.
    ///
    /// The edge detectors of §9.5 latch every transition of every pin
    /// whether or not an interrupt is enabled, and `INTR`'s raw edge bits
    /// show it; but an unobserved waveform is not stepped edge by edge
    /// (module documentation, "Waveforms"). So the edges are worked out
    /// when somebody could tell: before a read of a register a pin's level
    /// or edges show through, before a write to the IO block (an `INTR`
    /// acknowledge, an `INTE` that starts observing a pin, the mux), and
    /// before a waveform's source moves on from where it could still be
    /// asked about what it did ([`PinBank::lazy_pins`] says whether it
    /// need call this). From the last such instant each source is asked
    /// for its levels and its next change, through the same input path a
    /// sample takes, until every pin concerned has both its edge bits set
    /// or `to` is reached — a few questions a pin however fast the
    /// waveform, and none at all for a pin whose bits are both set.
    ///
    /// Called with **no lock held**.
    pub fn settle_lazy(&self, to: u64) {
        if self.restoring.load(Ordering::Acquire) {
            return;
        }
        let lazy = self.lazy_pins.load(Ordering::Acquire)
            & self.pin_mask()
            & !self.outside.wired.load(Ordering::Acquire)
            & !self.resolved.load(Ordering::Acquire);
        let (from, mut pins, low, high) = {
            let mut inner = self.inner.lock();
            let state = &mut inner.state;
            if to <= state.lazy_at {
                return;
            }
            let from = core::mem::replace(&mut state.lazy_at, to);
            let (low, high) = (state.edge_low, state.edge_high);
            (from, lazy & !(low & high), low, high)
        };
        if pins == 0 {
            return;
        }
        let sources: Vec<Arc<dyn PinWave>> = self
            .wave_sources()
            .iter()
            .filter_map(Weak::upgrade)
            .collect();
        let words = self.words();
        let held = self.outside.held.load(Ordering::Acquire);
        let held_level = self.outside.held_level.load(Ordering::Acquire);
        let pulled_up = self.outside.pulled_up.load(Ordering::Acquire);
        // The pins' interrupt inputs at `t`, and when the first next moves.
        let sample = |t: u64, pins: u64| -> (u64, u64) {
            let mut next = NEVER;
            for source in &sources {
                if let Some(at) = source.wave_any(t, pins) {
                    next = next.min(at.max(t.saturating_add(1)));
                }
            }
            let inner = self.inner.lock();
            let mut levels = 0u64;
            for n in 0..self.pins {
                let bit = 1u64 << n;
                if pins & bit == 0 {
                    continue;
                }
                let hand = (held & bit != 0).then_some(held_level & bit != 0);
                if inner
                    .state
                    .input_of(n, &inner.ports, hand, pulled_up & bit != 0)
                    .1
                {
                    levels |= bit;
                }
            }
            (levels, next)
        };
        let (mut level, mut next) = sample(from, pins);
        let (mut rose, mut fell) = (0u64, 0u64);
        // Each step moves at least one pin, and a pin leaves after its
        // second edge: the bound is never reached by a real source.
        let mut steps = 4 * MAX_PINS;
        while next <= to && steps > 0 {
            steps -= 1;
            let (now, after) = sample(next, pins);
            rose |= now & !level & pins;
            fell |= level & !now & pins;
            level = now;
            next = after;
            pins &= !((low | fell) & (high | rose));
            if pins == 0 {
                break;
            }
        }
        let mut inner = self.inner.lock();
        self.put_words(&inner, words);
        let state = &mut inner.state;
        state.edge_high |= rose;
        state.edge_low |= fell;
    }

    /// What every claimed function presents now: for a question that asks
    /// the sources about other instants ([`PinBank::settle_lazy`],
    /// [`PinBank::lazy_inputs_at`]) to leave as it found it. The pads were
    /// last worked out from exactly these words, and the snapshot carries
    /// both; a word changed without them would be a pin that moves at the
    /// next refresh in one machine and not in another restored beside it.
    fn words(&self) -> Vec<(u64, u64)> {
        self.inner
            .lock()
            .ports
            .iter()
            .map(|port| port.levels())
            .collect()
    }

    /// Put back what [`PinBank::words`] took.
    fn put_words(&self, inner: &Inner, words: Vec<(u64, u64)>) {
        for (port, (out, oe)) in inner.ports.iter().zip(words) {
            port.out.store(out, Ordering::Release);
            port.oe.store(oe, Ordering::Release);
        }
    }

    /// The input after `INOVER`, at tick `at` of the bank's clock, of those
    /// pins in `mask` that a waveform nobody observes is on — `None` if
    /// there are none — as `(pins, levels)`. What a PIO instruction that
    /// was not in a program's memory sees on such a pin at the instant it
    /// executes. Commits nothing. Called with **no lock held**.
    #[must_use]
    pub fn lazy_inputs_at(&self, at: u64, mask: u64) -> Option<(u64, u64)> {
        let pins = self.lazy_pins.load(Ordering::Acquire)
            & mask
            & self.pin_mask()
            & !self.outside.wired.load(Ordering::Acquire)
            & !self.resolved.load(Ordering::Acquire);
        if pins == 0 {
            return None;
        }
        let words = self.words();
        for source in self.wave_sources() {
            if let Some(source) = source.upgrade() {
                let _ = source.wave(at, pins);
            }
        }
        let held = self.outside.held.load(Ordering::Acquire);
        let held_level = self.outside.held_level.load(Ordering::Acquire);
        let pulled_up = self.outside.pulled_up.load(Ordering::Acquire);
        let inner = self.inner.lock();
        let mut levels = 0u64;
        for n in 0..self.pins {
            let bit = 1u64 << n;
            if pins & bit == 0 {
                continue;
            }
            let hand = (held & bit != 0).then_some(held_level & bit != 0);
            if inner
                .state
                .input_of(n, &inner.ports, hand, pulled_up & bit != 0)
                .0
            {
                levels |= bit;
            }
        }
        self.put_words(&inner, words);
        Some((pins, levels))
    }

    /// Before a guest read of anything a pin's level shows through: a net
    /// that resolves itself can move without this bank being told, when no
    /// wire runs back into the pin.
    fn poll(&self, attrs: MemAttrs) {
        if attrs.debug {
            return;
        }
        let lazy = self.lazy_pins.load(Ordering::Acquire);
        if lazy != 0 {
            // A waveform nobody is told the edges of: the edges it made up
            // to the instant of this read, and its level then.
            let at = self.now(attrs.requester.0);
            self.settle_lazy(at);
            for source in self.wave_sources() {
                if let Some(source) = source.upgrade() {
                    let _ = source.wave(at, lazy);
                }
            }
            self.refresh(true);
        } else if self.resolved.load(Ordering::Acquire) != 0 {
            self.sample(true);
        }
    }

    // -- the SIO's view ----------------------------------------------------

    /// The SIO's `GPIO_OUT` word for this bank, one bit per pin.
    #[must_use]
    pub fn sio_out(&self) -> u64 {
        self.inner.lock().state.sio_out
    }

    /// The SIO's `GPIO_OE` word for this bank, one bit per pin.
    #[must_use]
    pub fn sio_oe(&self) -> u64 {
        self.inner.lock().state.sio_oe
    }

    /// Write `bits` to the pins in `mask` of one of the SIO's words through
    /// `op` — the register itself, or its `_SET`, `_CLR` or `_XOR` twin. One
    /// critical section, so two cores' writes land in some order and neither
    /// is lost (§3.1.3).
    pub fn sio_write(&self, word: SioWord, op: AliasOp, mask: u64, bits: u64) {
        {
            let mut inner = self.inner.lock();
            // Only pins the package has: on an RP2350A the SIO's bits for
            // GPIO30 and up are absent.
            let mask = mask & self.pin_mask();
            let bits = bits & mask;
            let slot = match word {
                SioWord::Out => &mut inner.state.sio_out,
                SioWord::Oe => &mut inner.state.sio_oe,
            };
            *slot = match op {
                AliasOp::Write => (*slot & !mask) | bits,
                AliasOp::Xor => *slot ^ bits,
                AliasOp::Set => *slot | bits,
                AliasOp::Clear => *slot & !bits,
            };
        }
        self.refresh(true);
    }

    /// What the SIO's `GPIO_IN` reads for this bank: each pin's input, after
    /// its input enable and `INOVER` (§9.8: whatever function is selected).
    #[must_use]
    pub fn inputs(&self, attrs: MemAttrs) -> u64 {
        self.poll(attrs);
        self.inner.lock().state.to_peri
    }

    // -- the pads' view ----------------------------------------------------

    /// Pad `n`'s control register.
    #[must_use]
    pub fn pad(&self, n: usize) -> u32 {
        if n >= self.shape.decoded {
            return 0;
        }
        u32::from(self.inner.lock().state.pad[n])
    }

    /// Write pad `n`'s control register through `op`.
    pub fn pad_write(&self, n: usize, op: AliasOp, wdata: u32) {
        if n >= self.shape.decoded {
            return;
        }
        let connects = {
            let mut inner = self.inner.lock();
            let old = u32::from(inner.state.pad[n]);
            let new = op.apply(old, wdata) & PAD_MASK;
            inner.state.pad[n] = new as u16;
            self.reselect(&inner);
            (old ^ new) & (PAD_IE | PAD_OD | PAD_ISO) != 0
        };
        self.refresh(true);
        if connects {
            self.connections_changed();
        }
    }

    /// What a function carries or listens on changed without the mux
    /// moving — a pad's input enable, output disable or isolation — and
    /// possibly without any level moving either: tell the clients, as after
    /// a mux write. Called with **no lock held**.
    fn connections_changed(&self) {
        for watch in self.watchers() {
            if let Some(client) = watch.client.upgrade() {
                client.after_mux_change();
            }
        }
    }

    // -- the outside world -------------------------------------------------

    /// Take hold of pin `n` from outside the chip, or let go of it.
    ///
    /// `Some(level)` is something driving the pin hard: it overrules the
    /// pad's pull, shows on the pin's wire wherever the pad is not driving
    /// itself, and is what the pin reads. What an embedder or a test needs
    /// for a button without building a net.
    pub fn set_external(&self, n: usize, level: Option<bool>) {
        if n >= self.pins {
            return;
        }
        let bit = 1u64 << n;
        match level {
            Some(level) => {
                if level {
                    self.outside.held_level.fetch_or(bit, Ordering::AcqRel);
                } else {
                    self.outside.held_level.fetch_and(!bit, Ordering::AcqRel);
                }
                self.outside.held.fetch_or(bit, Ordering::AcqRel);
            }
            None => {
                self.outside.held.fetch_and(!bit, Ordering::AcqRel);
            }
        }
        let before = self.inputs_now() & bit;
        self.refresh(true);
        let inputs = self.inputs_now();
        if inputs & bit != before {
            return;
        }
        // Taking hold of a pin at the level its pull already had it at moves
        // nothing, and is still news to a peripheral that tells a driven
        // line from a floating one ([`PinBank::outside_driven`]).
        for watch in self.watchers() {
            if watch.mask & bit != 0
                && let Some(client) = watch.client.upgrade()
            {
                client.inputs_changed(inputs, bit);
            }
        }
    }

    /// Say which of the pins in `mask` have a board's pull-up resistor on
    /// them: an undriven pin so marked reads high whatever its pad's own
    /// pulls say, and presents a weak high to its wire. What an I2C
    /// controller does for the pins muxed to a bus that has targets on it —
    /// the resistors are on the bus, and so on whichever pins are.
    ///
    /// Called with **no lock held**.
    pub fn set_board_pull_ups(&self, mask: u64, pins: u64) {
        let old = self.outside.pulled_up.load(Ordering::Acquire);
        let new = (old & !mask) | (pins & mask);
        if new != old {
            self.outside.pulled_up.store(new, Ordering::Release);
            self.refresh(true);
        }
    }

    /// One bit per pin something outside the chip is driving: held with
    /// [`PinBank::set_external`], at the end of a wire into the pin, or on a
    /// net that resolves itself. Lock-free.
    #[must_use]
    pub fn outside_driven(&self) -> u64 {
        self.outside.held.load(Ordering::Acquire)
            | self.outside.wired.load(Ordering::Acquire)
            | self.resolved.load(Ordering::Acquire)
    }

    /// The level at pad `n`, as last sampled.
    #[must_use]
    pub fn pin_level(&self, n: usize) -> bool {
        n < self.pins && self.inner.lock().state.pad_levels & (1 << n) != 0
    }

    /// A wire into pin `n` changed level.
    fn wire_in(&self, n: usize, high: bool) {
        let bit = 1u64 << n;
        if high {
            self.outside.level.fetch_or(bit, Ordering::AcqRel);
        } else {
            self.outside.level.fetch_and(!bit, Ordering::AcqRel);
        }
        self.outside.wired.fetch_or(bit, Ordering::AcqRel);
        self.refresh(true);
    }

    fn connect_pin(&self, n: usize, source: WireSource) {
        let bit = 1u64 << n;
        {
            let mut out = self.out.lock();
            if source.wire().mode().is_resolved() {
                self.resolved.fetch_or(bit, Ordering::AcqRel);
            } else {
                self.resolved.fetch_and(!bit, Ordering::AcqRel);
            }
            out[n] = Some(source);
        }
        self.reobserve();
        self.announce_pin(n);
        self.observed_now();
    }

    fn announce_pin(&self, n: usize) {
        self.inner.lock().dirty |= 1 << n;
        self.refresh(true);
    }

    fn connect_irq(&self, cpu: usize, source: WireSource) {
        self.irq.lock()[cpu] = Some(source);
        self.announce_irq(cpu);
    }

    fn announce_irq(&self, cpu: usize) {
        self.inner.lock().irq_driven[cpu] = None;
        self.sample(true);
    }

    // -- lifecycle ---------------------------------------------------------

    /// Back to power-on. The pins are then sampled where the outside world
    /// has them, without that counting as an edge.
    pub fn reset(&self) {
        {
            let mut inner = self.inner.lock();
            inner.state = State::power_on(&self.pad_reset);
            inner.dirty = u64::MAX;
            inner.irq_driven = [None; IRQ_OUTPUTS];
            self.reselect(&inner);
        }
        self.reobserve();
        self.refresh(false);
        for watch in self.watchers() {
            if let Some(client) = watch.client.upgrade() {
                client.after_mux_change();
            }
        }
        self.rewave(None);
    }

    /// The IO block's `RESETS` line went high: the function mux and the
    /// interrupt registers return to their reset values. The pad registers,
    /// the SIO's words and the outside world are not this block's and stay
    /// (see the module documentation, "The `RESETS` lines").
    ///
    /// Called with **no lock held**. A pin that falls to its pull because
    /// its function went away does not latch an edge: the detectors are in
    /// the block being reset.
    pub fn reset_io(&self) {
        let watchers = self.watchers();
        for watch in &watchers {
            if let Some(client) = watch.client.upgrade() {
                client.before_mux_change();
            }
        }
        {
            let mut inner = self.inner.lock();
            let state = &mut inner.state;
            state.ctrl = [FUNCSEL_NULL; MAX_PINS];
            state.edge_low = 0;
            state.edge_high = 0;
            state.inte = [[0; MAX_GROUPS]; 3];
            state.intf = [[0; MAX_GROUPS]; 3];
            self.reselect(&inner);
        }
        self.reobserve();
        self.refresh(false);
        for watch in &watchers {
            if let Some(client) = watch.client.upgrade() {
                client.after_mux_change();
            }
        }
        self.rewave(None);
    }

    /// The pads' `RESETS` line went high: every pad register returns to its
    /// reset value **except `ISO`** (§9.7), so an isolated pad's pin keeps
    /// what its latch holds and a transparent one takes its reset pulls.
    ///
    /// Called with **no lock held**. A pin that moves is an edge to the IO
    /// block, which is a different block and is not being reset.
    pub fn reset_pads(&self) {
        {
            let mut inner = self.inner.lock();
            let iso = PAD_ISO as u16;
            for (pad, reset) in inner.state.pad.iter_mut().zip(&self.pad_reset) {
                *pad = (*reset & !iso) | (*pad & iso);
            }
            self.reselect(&inner);
        }
        self.refresh(true);
        self.connections_changed();
    }

    /// Write the bank's state to a snapshot chunk.
    ///
    /// # Errors
    ///
    /// Whatever the writer reports.
    pub fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.io_reset.save(w)?;
        let state = self.inner.lock().state;
        let (decoded, groups) = (self.shape.decoded, self.shape.groups);
        for n in 0..decoded {
            w.write_u32(state.ctrl[n])?;
            w.write_u16(state.pad[n])?;
            w.write_u8(state.latch[n])?;
        }
        for word in [
            state.sio_out,
            state.sio_oe,
            state.pad_levels,
            state.in_pad,
            state.to_peri,
            state.irq_levels,
            state.edge_low,
            state.edge_high,
            state.lazy_at,
        ] {
            w.write_u64(word)?;
        }
        for dest in 0..3 {
            for group in 0..groups {
                w.write_u32(state.inte[dest][group])?;
                w.write_u32(state.intf[dest][group])?;
            }
        }
        // What an embedder holds the pins at: the snapshot is of a board
        // somebody has a finger on, and the restored one has it too.
        w.write_u64(self.outside.held.load(Ordering::Acquire))?;
        w.write_u64(self.outside.held_level.load(Ordering::Acquire))?;
        // Where a board's pull-ups are follows from the mux and the board,
        // and whoever said so says so again — but a pin must not be sampled
        // without them in between, in whatever order the machine is put
        // back.
        w.write_u64(self.outside.pulled_up.load(Ordering::Acquire))?;
        w.write_u64(self.tick.load(Ordering::Relaxed))?;
        // What each function last presented. For a waveform that is "as of
        // the last time anybody looked" — no function of its source's state
        // — and the latches above were made from exactly these words: a
        // restored source that presented anything else would have the next
        // refresh move a pin that never moved.
        let words: Vec<(u32, u64, u64)> = {
            let inner = self.inner.lock();
            inner
                .ports
                .iter()
                .map(|port| {
                    let (out, oe) = port.levels();
                    (port.funcsel, out, oe)
                })
                .collect()
        };
        w.write_seq_len(words.len() as u64)?;
        for (funcsel, out, oe) in words {
            w.write_u32(funcsel)?;
            w.write_u64(out)?;
            w.write_u64(oe)?;
        }
        Ok(())
    }

    /// Replace the bank's state from a snapshot chunk.
    ///
    /// The wires are driven again from the restored state. The pins are
    /// **not** sampled, here or by anything else until
    /// [`PinBank::after_load`]: the levels the snapshot recorded stand, so
    /// that a neighbour which has not been restored yet cannot make an edge
    /// out of the difference. Each drives its wire again when it is.
    ///
    /// That has to cover more than this call. What a pin reads is derived
    /// from the wires, and the wires are the last thing a machine restores:
    /// until then a pin's input is whatever the machine being replaced last
    /// delivered. Driving this bank's own pins below already delivers to any
    /// pin jumpered to another, and each delivery samples *every* pin — so
    /// GP2 coming back onto GP3 found GP12 still at the old machine's level,
    /// against a restored `irq_levels` that said otherwise, and latched an
    /// edge that never happened into `INTR`. A sibling restored after the
    /// bank does the same through its own outputs.
    ///
    /// # Errors
    ///
    /// Whatever the reader reports.
    pub fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.begin_load();
        self.io_reset.load(r)?;
        let mut state = State::power_on(&self.pad_reset);
        let (decoded, groups) = (self.shape.decoded, self.shape.groups);
        let mask = self.pin_mask();
        for n in 0..decoded {
            state.ctrl[n] = r.read_u32()? & CTRL_MASK;
            state.pad[n] = r.read_u16()? & PAD_MASK as u16;
            state.latch[n] = r.read_u8()? & (L_OE | L_OUT | L_PAD);
        }
        state.sio_out = r.read_u64()?;
        state.sio_oe = r.read_u64()?;
        state.pad_levels = r.read_u64()? & mask;
        state.in_pad = r.read_u64()? & mask;
        state.to_peri = r.read_u64()? & mask;
        state.irq_levels = r.read_u64()? & mask;
        state.edge_low = r.read_u64()? & mask;
        state.edge_high = r.read_u64()? & mask;
        state.lazy_at = r.read_u64()?;
        for dest in 0..3 {
            for group in 0..groups {
                state.inte[dest][group] = r.read_u32()?;
                state.intf[dest][group] = r.read_u32()?;
            }
        }
        let held = r.read_u64()? & mask;
        let held_level = r.read_u64()? & mask;
        self.outside.held.store(held, Ordering::Release);
        self.outside.held_level.store(held_level, Ordering::Release);
        let pulled_up = r.read_u64()? & mask;
        self.outside.pulled_up.store(pulled_up, Ordering::Release);
        self.tick.store(r.read_u64()?, Ordering::Relaxed);
        self.mark.store(0, Ordering::Relaxed);
        self.next_event.store(NEVER, Ordering::Relaxed);
        let mut words = Vec::new();
        for _ in 0..r.read_seq_len(20)? {
            words.push((r.read_u32()?, r.read_u64()?, r.read_u64()?));
        }
        let (drives, lines) = {
            let mut inner = self.inner.lock();
            inner.state = state;
            // A function nobody has claimed here has nobody to present it.
            for (funcsel, out, oe) in words {
                if let Some(port) = inner.ports.iter().find(|p| p.funcsel == funcsel) {
                    port.out.store(out, Ordering::Release);
                    port.oe.store(oe, Ordering::Release);
                }
            }
            self.reselect(&inner);
            for n in 0..self.pins {
                let bit = 1u64 << n;
                let hand = (held & bit != 0).then_some(held_level & bit != 0);
                inner.driven[n] = inner.state.drive(n, hand, pulled_up & bit != 0);
            }
            inner.dirty = 0;
            let lines = inner.state.irq_lines(groups, self.pins, self.ns_mask());
            inner.irq_driven = lines.map(Some);
            (inner.driven, lines)
        };
        let sources = self.out.lock().clone();
        for (n, source) in sources.iter().enumerate() {
            if let Some(source) = source {
                source.drive(drives[n]);
            }
        }
        let irq = self.irq.lock().clone();
        for (source, line) in irq.iter().zip(lines) {
            if let Some(source) = source {
                source.set(Level::from_bool(line));
            }
        }
        Ok(())
    }

    /// A restore of the machine around the bank has begun: stop sampling the
    /// pins until [`PinBank::after_load`]. [`PinBank::load`] does this
    /// itself; it is public for the pads block, which writes its registers
    /// into the bank from a chunk of its own and may be restored first.
    pub fn begin_load(&self) {
        self.restoring.store(true, Ordering::Release);
    }

    /// The machine around the bank is restored
    /// ([`Device::after_load`]): the pins read what the saved machine's
    /// wires put on them, and are sampled again from the next thing that
    /// moves one.
    ///
    /// Nothing is sampled here. The restored state already says what was on
    /// every pin, and where the wires agree with it — which is everywhere,
    /// in a machine restored whole — a sample would change nothing. Where
    /// they do not, it is because something that is *not* in a snapshot has
    /// gone: a hand on a pin ([`PinBank::set_external`]). Letting go is then
    /// an edge like any other, on the first sample that sees it.
    pub fn after_load(&self) {
        // Which pins are observed, and the next waveform edge on one, are
        // derived: every source is back, so ask them — without sampling.
        self.reobserve();
        self.rewave(None);
        self.restoring.store(false, Ordering::Release);
        // Which pins are Non-secure is ACCESSCTRL's, restored beside this
        // bank in either order: the lines it splits are driven again.
        self.drive_irqs();
    }

    #[cfg(test)]
    pub(crate) fn snapshot_eq(&self, other: &PinBank) -> bool {
        // One lock at a time: both are DEVICE rank.
        let mine = self.inner.lock().state;
        mine == other.inner.lock().state
    }
}

/// The IO block's register file.
impl RegBlock for PinBank {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
        let value = self.read_register(offset, attrs);
        self.lazy.settle(self.next_event_tick());
        value
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
            // Whatever an acknowledge, an enable or the mux changes, the
            // edges up to this instant were made.
            if self.lazy_pins.load(Ordering::Acquire) != 0 {
                self.settle_lazy(self.now(attrs.requester.0));
            }
        }
        let result = self.write_register(offset, wdata, op, attrs);
        self.lazy.settle(self.next_event_tick());
        result
    }

    fn held_in_reset(&self) -> bool {
        self.io_reset.held()
    }
}

impl PinBank {
    fn read_register(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let (decoded, groups, words) = (
            self.shape.decoded,
            self.shape.groups,
            self.shape.summary_words,
        );
        let visible = self.visible(attrs);
        if offset < (decoded as u64) * 8 {
            let n = (offset / 8) as usize;
            if visible & (1 << n) == 0 {
                return Ok(0);
            }
            if !offset.is_multiple_of(8) {
                return Ok(self.inner.lock().state.ctrl[n]);
            }
            if n >= self.pins {
                return Ok(0);
            }
            self.poll(attrs);
            let inner = self.inner.lock();
            let state = &inner.state;
            let (out, oe) = state.mux(n, &inner.ports);
            let bit = 1u64 << n;
            let mut status = 0;
            if out {
                status |= STATUS_OUTTOPAD;
            }
            if oe {
                status |= STATUS_OETOPAD;
            }
            if state.in_pad & bit != 0 {
                status |= STATUS_INFROMPAD;
            }
            if state.irq_levels & bit != 0 {
                status |= STATUS_IRQTOPROC;
            }
            return Ok(status);
        }
        if offset < IRQ_BASE {
            return Ok(0);
        }
        let mut index = ((offset - IRQ_BASE) / 4) as usize;
        self.poll(attrs);
        let inner = self.inner.lock();
        let state = &inner.state;
        // The summaries: per destination, Secure words then Non-secure.
        if index < 3 * 2 * words {
            let (dest, rest) = (index / (2 * words), index % (2 * words));
            // Secure words, then Non-secure: each pin is in the one its
            // `GPIO_NSMASK` bit puts it in.
            let ns = self.ns_mask();
            let (words_of, word) = if rest >= words {
                (ns, rest - words)
            } else {
                (!ns, rest)
            };
            let pending = state.summary(dest, groups, self.pins) & words_of & visible;
            return Ok((pending >> (32 * word)) as u32);
        }
        index -= 3 * 2 * words;
        if index < groups {
            return Ok(state.intr(index, self.pins) & nibble_mask(visible, index));
        }
        index -= groups;
        let (dest, rest) = (index / (3 * groups), index % (3 * groups));
        if dest >= 3 {
            return Ok(0);
        }
        let group = rest % groups;
        Ok(nibble_mask(visible, group)
            & match rest / groups {
                0 => state.inte[dest][group],
                1 => state.intf[dest][group],
                _ => state.ints(dest, group, self.pins),
            })
    }

    fn write_register(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        let visible = self.visible(attrs);
        let (decoded, groups, words) = (
            self.shape.decoded,
            self.shape.groups,
            self.shape.summary_words,
        );
        if offset < (decoded as u64) * 8 {
            // A pin not granted to Non-secure code: its `CTRL` "is
            // read-only zero" to it (§10.6.1).
            if offset.is_multiple_of(8) || visible & (1 << (offset / 8)) == 0 {
                return Ok(());
            }
            // The mux may move a pin between functions.
            let n = (offset / 8) as usize;
            self.change_mux(|bank, ctrl| {
                ctrl[n] = bank.allowed_ctrl(n, op.apply(ctrl[n], wdata) & CTRL_MASK);
            });
            return Ok(());
        }
        let mut enables = false;
        {
            let mut inner = self.inner.lock();
            let state = &mut inner.state;
            if offset >= IRQ_BASE {
                let index = ((offset - IRQ_BASE) / 4) as usize;
                let Some(index) = index.checked_sub(3 * 2 * words) else {
                    return Ok(());
                };
                let nibbles = nibble_mask(visible, index % groups);
                if index < groups {
                    // `INTR`: the edge bits are write-one-to-clear, and the
                    // ones are the data whichever alias carried them — the
                    // SDK acknowledges with a plain write, and a `hw_clear_bits`
                    // must clear what it names and nothing else.
                    for k in 0..8 {
                        let n = index * 8 + k;
                        if n >= self.pins {
                            break;
                        }
                        let events = (wdata & nibbles) >> (k * 4);
                        if events & 0b0100 != 0 {
                            state.edge_low &= !(1 << n);
                        }
                        if events & 0b1000 != 0 {
                            state.edge_high &= !(1 << n);
                        }
                    }
                } else {
                    let index = index - groups;
                    let (dest, rest) = (index / (3 * groups), index % (3 * groups));
                    if dest >= 3 {
                        return Ok(());
                    }
                    let group = rest % groups;
                    let slot = match rest / groups {
                        0 => &mut state.inte[dest][group],
                        1 => &mut state.intf[dest][group],
                        _ => return Ok(()),
                    };
                    let old = *slot;
                    *slot = (op.apply(old, wdata) & nibbles) | (old & !nibbles);
                    enables = rest / groups == 0 && *slot != old;
                }
            } else {
                return Ok(());
            }
        }
        if enables {
            // An enabled interrupt is somebody watching the pin's edges.
            let before = self.observed.load(Ordering::Acquire);
            self.reobserve();
            if self.observed.load(Ordering::Acquire) != before {
                self.rewave(Some(false));
            }
        }
        self.refresh(true);
        Ok(())
    }
}

/// The four-bit fields of interrupt register word `group` that belong to
/// the pins in `pins`.
fn nibble_mask(pins: u64, group: usize) -> u32 {
    let mut mask = 0u32;
    for k in 0..8 {
        if pins >> (group * 8 + k) & 1 != 0 {
            mask |= 0xf << (k * 4);
        }
    }
    mask
}

/// The IO block's `RESETS` line.
impl Resettable for PinBank {
    fn reset_input(&self) -> &ResetInput {
        &self.io_reset
    }

    fn line_reset(&self) {
        self.reset_io();
    }
}

// ---------------------------------------------------------------------------
// the device both IO blocks are
// ---------------------------------------------------------------------------

/// What a block's pins are called in a `wire` statement.
#[derive(Debug, Clone, Copy)]
pub enum PinNames {
    /// `prefix0` … `prefix{n-1}`.
    Bank(&'static str),
    /// One name per pin, in pin order.
    Named(&'static [&'static str]),
}

/// An RP2350 IO block: `IO_BANK0` or `IO_QSPI`. The device that owns a
/// [`PinBank`], its pins' wires and its interrupt outputs.
#[derive(Debug)]
pub struct IoBank {
    class: &'static DeviceClass,
    bank: Arc<PinBank>,
    names: PinNames,
    region: RegionRef,
    /// The pins a wire runs into. The device keeps the strong reference: a
    /// net holds its sinks weakly.
    sinks: Mutex<Vec<Arc<PinSink>>>,
}

impl IoBank {
    /// Wrap `bank` as a device of `class`.
    #[must_use]
    pub fn new(class: &'static DeviceClass, bank: Arc<PinBank>, names: PinNames) -> IoBank {
        let region = Arc::new(Region::io(
            bank.shape.name,
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&bank))),
        ));
        IoBank {
            class,
            bank,
            names,
            region,
            sinks: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// The bank, for a sibling built by hand rather than by a machine file.
    #[must_use]
    pub fn bank(&self) -> &Arc<PinBank> {
        &self.bank
    }

    fn pin(&self, port: &str) -> Option<usize> {
        match self.names {
            PinNames::Bank(prefix) => {
                port_index(port, prefix, self.bank.pins as u32).map(|n| n as usize)
            }
            PinNames::Named(names) => names.iter().position(|name| *name == port),
        }
    }

    fn irq(port: &str) -> Option<usize> {
        if port == DORMANT_WAKE_PIN {
            return Some(2);
        }
        port_index(port, "irq", 2)
            .map(|n| n as usize)
            .or_else(|| port_index(port, "irq_ns", 2).map(|n| 3 + n as usize))
    }
}

impl Device for IoBank {
    fn class(&self) -> &'static DeviceClass {
        self.class
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.bank.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        self.bank.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.bank.load(r)
    }

    fn after_load(&self) {
        self.bank.after_load();
    }

    fn is_lazy(&self) -> bool {
        // Only on a board that gave the block a clock: without one there is
        // no instant for a waveform's edge to happen at, and the pins carry
        // levels only.
        self.bank.timed.load(Ordering::Acquire)
    }

    fn current_tick(&self) -> u64 {
        self.bank.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.bank.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.bank.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that a write which starts a waveform can be placed where its
        // processor stands ([`PinBank::now`]).
        handle.read_at_readers();
        self.bank.lazy.attach(handle);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == PIN_BANK)
            .then(|| Export::Opaque(Arc::clone(&self.bank) as Arc<dyn Any + Send + Sync>))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if let Some(cpu) = IoBank::irq(port) {
            self.bank.connect_irq(cpu, source);
            return Ok(());
        }
        let n = self.pin(port).ok_or_else(|| Error::Config {
            at: port.to_string(),
            message: format!(
                "an `{}` drives `irq0`, `irq1` and its {} pins; `{port}` is none of them",
                self.class.name, self.bank.pins
            ),
        })?;
        self.bank.connect_pin(n, source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if let Some(cpu) = IoBank::irq(port) {
            self.bank.announce_irq(cpu);
        } else if let Some(n) = self.pin(port) {
            self.bank.announce_pin(n);
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = resetin::sink(&self.bank, port, sources) {
            return Some(pin);
        }
        let n = self.pin(port)?;
        let pin = Arc::new(PinSink {
            bank: Arc::clone(&self.bank),
            pin: n,
            inputs: FanIn::new(sources),
        });
        self.sinks.lock().push(Arc::clone(&pin));
        Some(SinkPin {
            sink: pin,
            line: n as u32,
        })
    }
}

impl Instance for IoBank {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        self.bank
            .timed
            .store(ctx.domain().is_some(), Ordering::Release);
        Ok(())
    }
}

/// The constructor both classes' `DeviceClass::construct` want.
pub(crate) fn boxed(io: Result<IoBank>) -> Result<Box<dyn Device>> {
    Ok(Box::new(io?))
}

/// One pin, as something a wire can drive. Keeps a [`FanIn`] because a
/// per-sink net hands it each driver's own level.
#[derive(Debug)]
struct PinSink {
    bank: Arc<PinBank>,
    pin: usize,
    inputs: FanIn,
}

impl WireSink for PinSink {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        self.bank.wire_in(self.pin, high);
    }
}

/// What the pin-facing blocks' tests share: a probe on a wire, and the
/// register spellings of the SDK's `hardware_gpio` calls.
#[cfg(test)]
pub(crate) mod testkit {
    use super::*;
    use crate::core::sync::AtomicU32;
    use crate::core::wire::{Pull, Wire, WireIdAllocator};

    /// A sink that remembers the last level it was told.
    #[derive(Debug, Default)]
    pub(crate) struct Probe(AtomicU32);

    impl Probe {
        pub(crate) fn high(&self) -> bool {
            self.0.load(Ordering::Relaxed) != 0
        }
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.0.store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    /// Put an ordinary one-driver wire on `port` and watch it.
    pub(crate) fn probe(dev: &dyn Device, port: &str) -> Arc<Probe> {
        let id = WireIdAllocator::new().alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(port, WireSource::new(wire, id))
            .expect("the device drives this port");
        probe
    }

    /// Put `port` on a net that resolves itself, with one other driver on it
    /// and a wire back into the pin: the two statements a board file writes.
    /// Returns the other driver and a probe on the net.
    pub(crate) fn resolved_net(
        dev: &dyn Device,
        port: &str,
        pull: Pull,
    ) -> (WireSource, Arc<Probe>) {
        let ids = WireIdAllocator::new();
        let (pin_id, other_id) = (ids.alloc(), ids.alloc());
        let probe = Arc::new(Probe::default());
        let back = dev
            .sink(port, &[other_id])
            .expect("the pin is an input too");
        let wire = Wire::builder()
            .sources(&[pin_id, other_id])
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .sink(back.sink, back.line)
            .resolved(pull)
            .build_shared();
        dev.connect(port, WireSource::new(Arc::clone(&wire), pin_id))
            .expect("the device drives this port");
        (WireSource::new(wire, other_id), probe)
    }

    /// Join `a` and `b` into one net that resolves itself, each pin driving
    /// it and reading it back: `wire dev.a -> dev.b { pull = "up" }`, what a
    /// board file writes for an open-drain bus.
    pub(crate) fn shared_net(dev: &dyn Device, a: &str, b: &str, pull: Pull) -> Arc<Wire> {
        let ids = WireIdAllocator::new();
        let (a_id, b_id) = (ids.alloc(), ids.alloc());
        let back_a = dev.sink(a, &[a_id, b_id]).expect("the pin is an input");
        let back_b = dev.sink(b, &[a_id, b_id]).expect("the pin is an input");
        let wire = Wire::builder()
            .sources(&[a_id, b_id])
            .sink(back_a.sink, back_a.line)
            .sink(back_b.sink, back_b.line)
            .resolved(pull)
            .build_shared();
        dev.connect(a, WireSource::new(Arc::clone(&wire), a_id))
            .expect("the pin drives");
        dev.connect(b, WireSource::new(Arc::clone(&wire), b_id))
            .expect("the pin drives");
        wire
    }

    /// What firmware presents: Secure, privileged. A Non-secure access sees
    /// only the pins `GPIO_NSMASK` grants.
    pub(crate) const A: MemAttrs = MemAttrs {
        secure: true,
        privileged: true,
        ..MemAttrs::DEFAULT
    };

    /// `gpio_set_function(n, funcsel)`: input enabled, output not disabled,
    /// the function selected, isolation off.
    pub(crate) fn mux(bank: &PinBank, n: usize, funcsel: u32) {
        bank.pad_write(n, AliasOp::Xor, (bank.pad(n) ^ PAD_IE) & (PAD_IE | PAD_OD));
        wr(bank, n as u64 * 8 + 4, funcsel);
        bank.pad_write(n, AliasOp::Clear, PAD_ISO);
    }

    /// `gpio_pull_up(n)`.
    pub(crate) fn pull_up(bank: &PinBank, n: usize) {
        bank.pad_write(
            n,
            AliasOp::Xor,
            (bank.pad(n) ^ PAD_PUE) & (PAD_PUE | PAD_PDE),
        );
    }

    pub(crate) fn rd(block: &impl RegBlock, offset: u64) -> u32 {
        block.read_reg(offset, A).unwrap()
    }

    pub(crate) fn wr(block: &impl RegBlock, offset: u64, value: u32) {
        block.write_reg(offset, value, AliasOp::Write, A).unwrap();
    }

    pub(crate) fn alias(block: &impl RegBlock, offset: u64, op: AliasOp, value: u32) {
        block.write_reg(offset, value, op, A).unwrap();
    }

    /// `hw_write_masked`: an XOR-alias write of the bits that differ.
    pub(crate) fn write_masked(block: &impl RegBlock, offset: u64, values: u32, mask: u32) {
        let xor = (rd(block, offset) ^ values) & mask;
        alias(block, offset, AliasOp::Xor, xor);
    }
}

#[cfg(test)]
mod tests {
    use super::testkit::*;
    use super::*;
    use crate::core::wire::Pull;
    use crate::dev::rp2::{io_bank0, io_qspi};

    /// A peripheral that writes down what the bank tells it.
    #[derive(Debug, Default)]
    struct Recorder {
        inputs: Mutex<Vec<(u64, u64)>>,
        mux: Mutex<Vec<&'static str>>,
    }

    impl PinClient for Recorder {
        fn inputs_changed(&self, inputs: u64, changed: u64) {
            self.inputs.lock().push((inputs, changed));
        }
        fn before_mux_change(&self) {
            self.mux.lock().push("before");
        }
        fn after_mux_change(&self) {
            self.mux.lock().push("after");
        }
    }

    #[test]
    fn a_claimed_function_drives_the_pins_that_select_it() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let pin2 = probe(&io, "gpio2");
        let uart = bank.function(2);
        assert_eq!(uart.funcsel(), 2);
        assert!(
            Arc::ptr_eq(&uart, &bank.function(2)),
            "one handle a function"
        );
        // Driven, but selected nowhere: nothing shows.
        bank.drive_function(&uart, 0b1100, 0b0100, 0b1100);
        assert_eq!(uart.selected(), 0);
        assert!(!pin2.high());
        // gpio_set_function(2, GPIO_FUNC_UART): the level is switched through.
        sio_pin(bank, 2);
        wr(&**bank, 2 * 8 + CTRL, 2);
        assert_eq!(uart.selected(), 1 << 2);
        assert!(pin2.high() && bank.pin_level(2));
        assert_eq!(rd(&**bank, 2 * 8) & (1 << 9 | 1 << 13), 1 << 9 | 1 << 13);
        // A second owner of the same function number keeps its own pins.
        bank.drive_function(&uart, 0b1_0000, 0b1_0000, 0b1_0000);
        assert_eq!(uart.levels(), (0b1_0100, 0b1_1100));
        bank.drive_function(&uart, 0b0100, 0, 0b0100);
        assert!(!pin2.high());
        // The overrides still stand between the function and the pad.
        alias(&**bank, 2 * 8 + CTRL, AliasOp::Set, 3 << CTRL_OUTOVER_LSB);
        assert!(pin2.high());
        // Back to the SIO: the function's word no longer reaches the pin.
        wr(&**bank, 2 * 8 + CTRL, FUNCSEL_SIO);
        assert_eq!(uart.selected(), 0);
        assert!(!pin2.high());
        // The words are the peripheral's, and outlive the bank's reset.
        bank.reset();
        assert_eq!(uart.levels(), (0b1_0000, 0b1_1100));
    }

    #[test]
    fn a_watcher_hears_of_the_inputs_it_asked_about_and_of_the_mux() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let recorder = Arc::new(Recorder::default());
        let client: Weak<dyn PinClient> = Arc::downgrade(&recorder) as Weak<dyn PinClient>;
        bank.watch(client, 1 << 5);
        sio_pin(bank, 5);
        sio_pin(bank, 6);
        // For each pin: the pad's input enable, the mux, the isolation.
        let one = ["after", "before", "after", "after"];
        assert_eq!(*recorder.mux.lock(), [one, one].concat());
        assert!(recorder.inputs.lock().is_empty());
        // Not the pin it watches.
        bank.set_external(6, Some(true));
        assert!(recorder.inputs.lock().is_empty());
        bank.set_external(5, Some(true));
        assert_eq!(*recorder.inputs.lock(), [(0b110_0000, 1 << 5)]);
        assert_eq!(bank.inputs_now(), 0b110_0000);
        // INOVER is in front of what a peripheral sees.
        alias(&**bank, 5 * 8 + CTRL, AliasOp::Set, 1 << CTRL_INOVER_LSB);
        assert_eq!(recorder.inputs.lock().last(), Some(&(0b100_0000, 1 << 5)));
        // A watcher that has gone away is simply not called.
        drop(recorder);
        bank.set_external(5, Some(false));
    }

    #[test]
    fn the_function_table_is_the_datasheets() {
        use super::table::{Spi, Uart};
        // Table 677, a row at a time.
        assert_eq!(
            table::uart(0, Uart::Tx) & 0x3fff_ffff,
            1 | 1 << 12 | 1 << 16 | 1 << 28
        );
        assert_eq!(
            table::uart(0, Uart::Rx) & 0x3fff_ffff,
            1 << 1 | 1 << 13 | 1 << 17 | 1 << 29
        );
        assert_eq!(
            table::uart(1, Uart::Tx) & 0x3fff_ffff,
            1 << 4 | 1 << 8 | 1 << 20 | 1 << 24
        );
        assert_eq!(table::uart(1, Uart::Cts) & 0xffff, 1 << 6 | 1 << 10);
        assert_eq!(table::uart(0, Uart::Rts) & 0xffff, 1 << 3 | 1 << 15);
        // GPIO 44–47 are UART0 again.
        assert_ne!(table::uart(0, Uart::Tx) & (1 << 44), 0);
        // UART_AUX: TX where F2 has CTS, RX where it has RTS.
        assert_eq!(table::uart_aux(0, Uart::Tx) & 0xffff, 1 << 2 | 1 << 14);
        assert_eq!(table::uart_aux(1, Uart::Rx) & 0xffff, 1 << 7 | 1 << 11);
        assert_eq!(table::uart_aux(0, Uart::Cts), 0);
        assert_eq!(
            table::spi(0, Spi::Rx) & 0x3fff_ffff,
            1 | 1 << 4 | 1 << 16 | 1 << 20
        );
        assert_eq!(table::spi(0, Spi::Sck) & 0xff, 1 << 2 | 1 << 6);
        assert_eq!(table::spi(1, Spi::Csn) & 0xffff, 1 << 9 | 1 << 13);
        assert_eq!(table::spi(1, Spi::Tx) & 0xffff, 1 << 11 | 1 << 15);
        assert_eq!(table::i2c(0, false) & 0xff, 1 | 1 << 4);
        assert_eq!(table::i2c(0, true) & 0xff, 1 << 1 | 1 << 5);
        assert_eq!(table::i2c(1, false) & 0xff, 1 << 2 | 1 << 6);
        assert_eq!(table::i2c(1, true) & 0xff, 1 << 3 | 1 << 7);
        assert_eq!(table::pwm_slice(0), 0);
        assert_eq!(table::pwm_slice(13), 6);
        assert_eq!(table::pwm_slice(16), 0);
        assert_eq!(table::pwm_slice(33), 8);
        assert_eq!(table::pwm_slice(47), 11);
        assert_eq!(table::pwm(5, false), 1 << 10 | 1 << 26);
        assert_eq!(table::pwm(5, true), 1 << 11 | 1 << 27);
        assert_eq!(table::pwm(9, true), 1 << 35 | 1 << 43);
        // Table 679, the QSPI bank: DP, DM, SCLK, SS, SD0–SD3.
        assert_eq!(table::qspi_uart(1, Uart::Tx), 1 << 0, "UART1 TX on DP");
        assert_eq!(table::qspi_uart(1, Uart::Rts), 1 << 3, "UART1 RTS on SS");
        assert_eq!(table::qspi_uart(0, Uart::Tx), 1 << 4, "UART0 TX on SD0");
        assert_eq!(table::qspi_uart(0, Uart::Rx), 1 << 5, "UART0 RX on SD1");
        assert_eq!(table::qspi_uart_aux(0, Uart::Tx), 1 << 6, "UART0 TX on SD2");
        assert_eq!(table::qspi_uart_aux(0, Uart::Rx), 1 << 7, "UART0 RX on SD3");
        assert_eq!(
            table::qspi_uart_aux(1, Uart::Tx),
            1 << 2,
            "UART1 TX on SCLK"
        );
        assert_eq!(table::qspi_uart_aux(1, Uart::Rx), 1 << 3, "UART1 RX on SS");
        // I2C has the user bank's pattern: I2C0 on DP/DM and SD0/SD1.
        assert_eq!(table::i2c(0, false) & 0xff, 1 | 1 << 4);
        assert_eq!(table::i2c(1, true) & 0xff, 1 << 3 | 1 << 7);
    }

    #[test]
    fn carried_and_listening_follow_the_mux_and_the_pad() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let uart = bank.function(FUNCSEL_UART);
        // Selected, but the pad is still as power-on left it: isolated and
        // deaf.
        wr(&**bank, CTRL, FUNCSEL_UART);
        assert_eq!(
            (uart.selected(), uart.carried(), uart.listening()),
            (1, 0, 0)
        );
        mux(bank, 0, FUNCSEL_UART);
        assert_eq!((uart.carried(), uart.listening()), (1, 1));
        // Output disable, either override that takes the signal away, and
        // isolation each disconnect the output; only IE the input.
        bank.pad_write(0, AliasOp::Set, PAD_OD);
        assert_eq!((uart.carried(), uart.listening()), (0, 1));
        bank.pad_write(0, AliasOp::Clear, PAD_OD | PAD_IE);
        assert_eq!((uart.carried(), uart.listening()), (1, 0));
        for (lsb, value, carried) in [
            (CTRL_OEOVER_LSB, 2, 0),
            (CTRL_OEOVER_LSB, 3, 1),
            (CTRL_OEOVER_LSB, 1, 0),
            (CTRL_OUTOVER_LSB, 1, 0),
            (CTRL_OUTOVER_LSB, 3, 0),
        ] {
            wr(&**bank, CTRL, FUNCSEL_UART | value << lsb);
            assert_eq!(uart.carried(), carried, "field at {lsb} = {value}");
        }
        wr(&**bank, CTRL, FUNCSEL_UART);
        bank.pad_write(0, AliasOp::Set, PAD_ISO);
        assert_eq!(uart.carried(), 0);
        // The pads' reset line spares ISO; the IO block's takes the mux.
        bank.reset_io();
        assert_eq!(
            (uart.selected(), uart.carried(), uart.listening()),
            (0, 0, 0)
        );
    }

    /// A square wave of half-period `half` on the pins in `pins` of one
    /// function, that counts how often it was asked.
    #[derive(Debug)]
    struct Square {
        bank: Arc<PinBank>,
        function: Arc<PinFunction>,
        pins: u64,
        half: u64,
        asked: Mutex<Vec<(u64, u64)>>,
    }

    impl PinWave for Square {
        fn wave(&self, tick: u64, pins: u64) -> Option<u64> {
            let pins = pins & self.pins & self.function.selected();
            if pins == 0 {
                return None;
            }
            self.asked.lock().push((tick, pins));
            let high = (tick / self.half) % 2 == 1;
            self.bank
                .present(&self.function, pins, if high { pins } else { 0 }, pins);
            (pins & self.function.watched() != 0).then(|| (tick / self.half + 1) * self.half)
        }

        fn wave_any(&self, tick: u64, pins: u64) -> Option<u64> {
            // Not counted: the questions `settle_lazy` asks.
            let pins = pins & self.pins & self.function.selected();
            if pins == 0 {
                return None;
            }
            let high = (tick / self.half) % 2 == 1;
            self.bank
                .present(&self.function, pins, if high { pins } else { 0 }, pins);
            Some((tick / self.half + 1) * self.half)
        }
    }

    fn square(io: &IoBank, pins: u64, half: u64) -> Arc<Square> {
        let bank = io.bank();
        let function = bank.function(FUNCSEL_PWM);
        let wave = Arc::new(Square {
            bank: Arc::clone(bank),
            function: Arc::clone(&function),
            pins,
            half,
            asked: Mutex::new(Vec::new()),
        });
        bank.wave_source(Arc::downgrade(&wave) as Weak<dyn PinWave>);
        bank.set_live(&function, pins, pins);
        wave
    }

    #[test]
    fn an_unobserved_waveform_is_asked_for_only_when_it_is_read() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let wave = square(&io, 1 << 4, 100);
        mux(bank, 4, FUNCSEL_PWM);
        wave.asked.lock().clear();
        // Time passes and nothing is scheduled or asked.
        assert_eq!(Device::next_event_tick(&io), None);
        Device::advance_to(&io, 150);
        assert!(wave.asked.lock().is_empty());
        // A read gets the level of its own instant; a debug read asks
        // nothing and changes nothing.
        assert_eq!(bank.inputs(MemAttrs::DEBUG) & (1 << 4), 0);
        assert!(wave.asked.lock().is_empty());
        assert_eq!(bank.inputs(A) & (1 << 4), 1 << 4);
        assert_eq!(*wave.asked.lock(), [(150, 1 << 4)]);
        Device::advance_to(&io, 210);
        assert_eq!(rd(&**bank, 4 * 8) & STATUS_INFROMPAD, 0);
        assert_eq!(Device::next_event_tick(&io), None);
        // The raw edge bits have every edge made, read or not.
        const ROSE: u32 = 0b1000 << 16;
        const FELL: u32 = 0b0100 << 16;
        assert_eq!(rd(&**bank, INTR0) & (ROSE | FELL), ROSE | FELL);
        wr(&**bank, INTR0, ROSE | FELL);
        // High from 300 to 400 and low again: a pulse no read saw.
        Device::advance_to(&io, 450);
        assert_eq!(rd(&**bank, INTR0) & (ROSE | FELL), ROSE | FELL);
        wr(&**bank, INTR0, ROSE | FELL);
        Device::advance_to(&io, 499);
        assert_eq!(rd(&**bank, INTR0) & (ROSE | FELL), 0);
        Device::advance_to(&io, 500);
        assert_eq!(rd(&**bank, INTR0) & (ROSE | FELL), ROSE, "on the tick");
        assert_eq!(Device::next_event_tick(&io), None);
    }

    #[test]
    fn an_observed_waveform_delivers_each_edge_on_its_tick() {
        // A wire on the pin, an enabled interrupt and a client that samples
        // it each make the pin observed.
        #[derive(Debug, Default)]
        struct Sampler(AtomicU64);
        impl PinClient for Sampler {
            fn inputs_changed(&self, _inputs: u64, _changed: u64) {}
            fn observed(&self) -> u64 {
                self.0.load(Ordering::Relaxed)
            }
        }

        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let wave = square(&io, 1 << 4 | 1 << 6 | 1 << 8, 100);
        for n in [4, 6, 8] {
            mux(bank, n, FUNCSEL_PWM);
        }
        let function = bank.function(FUNCSEL_PWM);
        assert_eq!(function.watched(), 0);

        let pin4 = probe(&io, "gpio4");
        assert_eq!(function.watched(), 1 << 4);
        assert_eq!(Device::next_event_tick(&io), Some(100));
        Device::advance_to(&io, 99);
        assert!(!pin4.high());
        Device::advance_to(&io, 100);
        assert!(pin4.high());
        assert_eq!(Device::next_event_tick(&io), Some(200));

        // An interrupt enabled on GP6: its edges latch as they happen.
        // Acknowledged first, as pico-sdk does: GP6 rose at 100 unobserved,
        // and the raw latch has that edge.
        let irq0 = probe(&io, "irq0");
        assert_eq!(rd(&**bank, INTR0) & (0b1000 << 24), 0b1000 << 24);
        wr(&**bank, INTR0, 0b1100 << 24);
        wr(&**bank, PROC0_INTE0, 0b1000 << 24);
        assert_eq!(function.watched(), 1 << 4 | 1 << 6);
        assert!(!irq0.high(), "acknowledged: no edge yet");
        Device::advance_to(&io, 200);
        assert!(!pin4.high() && !irq0.high());
        Device::advance_to(&io, 300);
        assert!(irq0.high(), "the rising edge at 300");
        assert_eq!(rd(&**bank, INTR0) & (0b1000 << 24), 0b1000 << 24);
        wr(&**bank, PROC0_INTE0, 0);
        assert_eq!(function.watched(), 1 << 4);

        // A client that starts sampling GP8.
        let sampler = Arc::new(Sampler::default());
        bank.watch(Arc::downgrade(&sampler) as Weak<dyn PinClient>, 1 << 8);
        sampler.0.store(1 << 8, Ordering::Relaxed);
        bank.observation_changed();
        assert_eq!(function.watched(), 1 << 4 | 1 << 8);
        wave.asked.lock().clear();
        Device::advance_to(&io, 400);
        assert_eq!(*wave.asked.lock(), [(400, 1 << 4 | 1 << 8)]);
        assert_eq!(bank.inputs_now() & (1 << 8), 0);

        // Muxed away, the pin is no longer the wave's and no event is owed.
        wr(&**bank, 4 * 8 + CTRL, FUNCSEL_NULL);
        sampler.0.store(0, Ordering::Relaxed);
        bank.observation_changed();
        assert_eq!(Device::next_event_tick(&io), None);
    }

    #[test]
    fn a_held_pin_and_the_banks_place_in_time_are_in_the_snapshot() {
        let saved = io_bank0::with_pins(30);
        sio_pin(saved.bank(), 7);
        saved.bank().set_external(7, Some(true));
        Device::advance_to(&saved, 1234);
        let restored = io_bank0::with_pins(30);
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(Device::current_tick(&restored), 1234);
        // Still held: the pull-down does not win it back, and nothing about
        // being restored is an edge.
        wr(&**restored.bank(), INTR0, 0xcccc_cccc);
        restored.bank().refresh(true);
        assert_eq!(restored.bank().inputs(A) & (1 << 7), 1 << 7);
        assert_eq!(rd(&**restored.bank(), INTR0) & 0xcccc_cccc, 0);
        restored.bank().set_external(7, None);
        assert_eq!(restored.bank().inputs(A) & (1 << 7), 0);
    }

    const CTRL: u64 = 4;
    const INTR0: u64 = 0x230;
    const PROC0_INTE0: u64 = 0x248;
    const PROC0_INTF0: u64 = 0x260;
    const PROC0_INTS0: u64 = 0x278;
    const PROC1_INTE0: u64 = 0x290;
    const PROC1_INTS0: u64 = 0x2c0;

    /// A Bank 0 pin the way `gpio_set_function(n, GPIO_FUNC_SIO)` leaves it:
    /// input on, output not disabled, function 5, isolation off.
    fn sio_pin(bank: &PinBank, n: usize) {
        bank.pad_write(n, AliasOp::Xor, (bank.pad(n) ^ PAD_IE) & (PAD_IE | PAD_OD));
        wr(bank, n as u64 * 8 + CTRL, FUNCSEL_SIO);
        bank.pad_write(n, AliasOp::Clear, PAD_ISO);
    }

    fn set(bank: &PinBank, word: SioWord, n: usize, on: bool) {
        let op = if on { AliasOp::Set } else { AliasOp::Clear };
        bank.sio_write(word, op, u64::MAX, 1 << n);
    }

    #[test]
    fn the_io_reset_line_returns_the_mux_and_the_interrupts_and_nothing_else() {
        use crate::dev::rp2::resetin::testkit as line;

        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let ops = Aliased(Arc::clone(bank));
        let bus = |offset: u64| {
            let mut word = [0u8; 4];
            crate::core::space::MemOps::read(&ops, offset, &mut word, A).unwrap();
            u32::from_le_bytes(word)
        };
        let (led, irq0) = (probe(&io, "gpio2"), probe(&io, "irq0"));
        let recorder = Arc::new(Recorder::default());
        bank.watch(Arc::downgrade(&recorder) as Weak<dyn PinClient>, 0);

        // GPIO2 an SIO output driving high; GPIO15 an input with a latched
        // rising edge enabled for core 0.
        let pin = line::released(&io);
        sio_pin(bank, 2);
        set(bank, SioWord::Oe, 2, true);
        set(bank, SioWord::Out, 2, true);
        sio_pin(bank, 15);
        let events = 0b1000u32 << (4 * (15 % 8));
        alias(&**bank, PROC0_INTE0 + 4, AliasOp::Set, events);
        bank.set_external(15, Some(true));
        assert!(led.high() && irq0.high());
        recorder.mux.lock().clear();

        line::set(&pin, true);
        // The pin stops being driven the moment the mux has no function,
        // and the interrupt goes with its enable.
        assert!(!led.high(), "FUNCSEL is NULL: nothing drives the pad");
        assert!(!irq0.high());
        assert_eq!(*recorder.mux.lock(), ["before", "after"]);
        // Held: the block reads zero and drops writes.
        assert_eq!(bus(2 * 8 + CTRL), 0);
        crate::core::space::MemOps::write(&ops, 2 * 8 + CTRL, &5u32.to_le_bytes(), A).unwrap();
        // The SIO is not in RESETS and still reads the pins.
        assert_eq!(bank.inputs(A) & (1 << 15), 1 << 15);

        line::set(&pin, false);
        assert_eq!(bus(2 * 8 + CTRL), FUNCSEL_NULL, "the write was dropped");
        assert_eq!(bus(15 * 8 + CTRL), FUNCSEL_NULL);
        assert_eq!(bus(PROC0_INTE0 + 4), 0);
        assert_eq!(bus(INTR0 + 4) >> 28, 0b0010, "no latched edge; level high");
        // What the line spares: the pad registers, the SIO's words, the
        // outside world.
        assert_eq!(bank.pad(2) & PAD_ISO, 0);
        assert_ne!(bank.pad(2), u32::from(PAD_RESET_BANK0));
        assert_eq!(bank.sio_out() & 4, 4);
        assert_eq!(bank.sio_oe() & 4, 4);
        // So selecting the SIO again is all it takes.
        wr(&**bank, 2 * 8 + CTRL, FUNCSEL_SIO);
        assert!(led.high());
    }

    #[test]
    fn the_pads_reset_line_spares_iso_and_what_an_isolated_pad_holds() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let (held, free) = (probe(&io, "gpio2"), probe(&io, "gpio3"));
        for n in [2, 3] {
            sio_pin(bank, n);
            set(bank, SioWord::Oe, n, true);
            set(bank, SioWord::Out, n, true);
        }
        // What the boot ROM does before it resets the pads: isolate.
        bank.pad_write(2, AliasOp::Set, PAD_ISO);
        assert!(held.high() && free.high());

        bank.reset_pads();
        // §9.7: "returns non-isolated pads to their reset state, but has no
        // effect on isolated pads". The reset value has the output stage
        // enabled (OD clear), so the transparent pad goes on driving.
        assert_eq!(bank.pad(2), 0x116, "isolated: ISO stays set");
        assert_eq!(bank.pad(3), 0x016, "not isolated: ISO stays clear");
        assert!(held.high(), "the latch holds the pin");
        assert!(free.high());
        // And the IO reset on top: the isolated pin still does not move.
        bank.reset_io();
        assert!(held.high(), "isolated through both resets");
        assert!(!free.high(), "no function, so the reset pull-down");
        bank.pad_write(2, AliasOp::Clear, PAD_ISO);
        assert!(!held.high(), "transparent again: nothing is driving");
    }

    #[test]
    fn a_pin_at_power_on_is_isolated_pulled_down_and_deaf() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let led = probe(&io, "gpio25");
        assert_eq!(rd(&**bank, 25 * 8 + CTRL), FUNCSEL_NULL);
        assert_eq!(bank.pad(25), 0x116);
        // The SIO may say what it likes: the mux is on the null function.
        set(bank, SioWord::Oe, 25, true);
        set(bank, SioWord::Out, 25, true);
        assert!(!led.high());
        // Function 5 alone does not reach the pad either: it is isolated.
        wr(&**bank, 25 * 8 + CTRL, FUNCSEL_SIO);
        assert!(!led.high());
        assert_eq!(
            rd(&**bank, 25 * 8) & (STATUS_OUTTOPAD | STATUS_OETOPAD),
            STATUS_OUTTOPAD | STATUS_OETOPAD,
            "the mux presents it; the latch holds it back"
        );
        // An outside level is not seen while the input buffer is off.
        bank.set_external(3, Some(true));
        assert_eq!(bank.inputs(A), 0);
        bank.pad_write(25, AliasOp::Clear, PAD_ISO);
        assert!(led.high(), "the latch is transparent again");
    }

    #[test]
    fn isolation_holds_what_the_pad_was_doing() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let led = probe(&io, "gpio2");
        sio_pin(bank, 2);
        set(bank, SioWord::Oe, 2, true);
        set(bank, SioWord::Out, 2, true);
        assert!(led.high());
        bank.pad_write(2, AliasOp::Set, PAD_ISO);
        set(bank, SioWord::Out, 2, false);
        wr(&**bank, 2 * 8 + CTRL, FUNCSEL_NULL);
        assert!(led.high(), "§9.7: the pad keeps its output while isolated");
        bank.pad_write(2, AliasOp::Clear, PAD_ISO);
        assert!(!led.high());
    }

    #[test]
    fn the_overrides_and_output_disable_stand_between_the_sio_and_the_pad() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let pin = probe(&io, "gpio7");
        sio_pin(bank, 7);
        let ctrl = 7 * 8 + CTRL;
        // OEOVER = enable, OUTOVER = high: driven with the SIO idle.
        wr(&**bank, ctrl, FUNCSEL_SIO | 3 << 14 | 3 << 12);
        assert!(pin.high());
        // OUTOVER = invert of an SIO zero is still high; of a one, low.
        wr(&**bank, ctrl, FUNCSEL_SIO | 3 << 14 | 1 << 12);
        assert!(pin.high());
        set(bank, SioWord::Out, 7, true);
        assert!(!pin.high());
        // The pad's OD wins over everything upstream; the pull-down is left.
        wr(&**bank, ctrl, FUNCSEL_SIO | 3 << 14 | 3 << 12);
        assert!(pin.high());
        bank.pad_write(7, AliasOp::Set, PAD_OD);
        assert!(!pin.high());
        assert_eq!(rd(&**bank, 7 * 8) & STATUS_OETOPAD, STATUS_OETOPAD);
        // INOVER: the peripherals see the inverse of the pad.
        bank.pad_write(7, AliasOp::Clear, PAD_OD);
        assert_eq!(bank.inputs(A) & (1 << 7), 1 << 7);
        wr(&**bank, ctrl, FUNCSEL_SIO | 3 << 14 | 3 << 12 | 1 << 16);
        assert_eq!(bank.inputs(A) & (1 << 7), 0);
        assert_eq!(rd(&**bank, 7 * 8) & STATUS_INFROMPAD, STATUS_INFROMPAD);
    }

    #[test]
    fn the_pulls_decide_an_undriven_pin_and_the_keeper_remembers() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        sio_pin(bank, 4);
        let level = || bank.inputs(A) & (1 << 4) != 0;
        assert!(!level(), "reset: pulled down");
        bank.pad_write(4, AliasOp::Xor, PAD_PUE | PAD_PDE);
        assert!(level(), "pull-up");
        bank.pad_write(4, AliasOp::Set, PAD_PDE);
        assert!(level(), "bus keeper: stays where it was");
        bank.set_external(4, Some(false));
        bank.set_external(4, None);
        assert!(!level(), "and where it was is now low");
        bank.pad_write(4, AliasOp::Clear, PAD_PUE | PAD_PDE);
        assert!(!level(), "nothing holds it: reads low");
    }

    #[test]
    fn a_pin_on_a_resolved_net_reads_the_net_and_presents_its_pull() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let (button, net) = resolved_net(&io, "gpio15", Pull::None);
        sio_pin(bank, 15);
        // gpio_pull_up(15)
        write_masked_pad(bank, 15, PAD_PUE, PAD_PUE | PAD_PDE);
        assert!(net.high(), "the pad's pull-up is on the net");
        assert_eq!(bank.inputs(A) & (1 << 15), 1 << 15);
        button.drive(Drive::Low);
        assert!(!net.high());
        assert_eq!(bank.inputs(A) & (1 << 15), 0);
        button.release();
        assert_eq!(bank.inputs(A) & (1 << 15), 1 << 15);
        // Driving the pin wins over its own pull, and reads back.
        set(bank, SioWord::Oe, 15, true);
        assert!(!net.high());
        assert_eq!(bank.inputs(A) & (1 << 15), 0);
    }

    fn write_masked_pad(bank: &PinBank, n: usize, values: u32, mask: u32) {
        bank.pad_write(n, AliasOp::Xor, (bank.pad(n) ^ values) & mask);
    }

    #[test]
    fn a_wire_into_a_pin_is_what_it_reads() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        sio_pin(bank, 9);
        let pin = Device::sink(&io, "gpio9", &[WireId::new(1)]).expect("a pin is an input");
        pin.sink.set_level(WireId::new(1), pin.line, Level::High);
        assert_eq!(bank.inputs(A), 1 << 9);
        assert!(bank.pin_level(9));
        pin.sink.set_level(WireId::new(1), pin.line, Level::Low);
        assert_eq!(bank.inputs(A), 0);
        assert!(
            Device::sink(&io, "gpio30", &[]).is_none(),
            "an RP2350A has 30"
        );
        assert!(Device::sink(&io, "gpio09", &[]).is_none());
    }

    #[test]
    fn a_non_secure_pin_is_its_own_and_interrupts_on_its_own_line() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let (irq1, ns1) = (probe(&io, "irq1"), probe(&io, "irq_ns1"));
        sio_pin(bank, 15);
        sio_pin(bank, 14);
        let nsp = A.with_secure(false);
        let events = 0b1100u32 << (4 * (15 % 8));
        let (intr1, inte1) = (INTR0 + 4, PROC1_INTE0 + 4);
        alias(&**bank, inte1, AliasOp::Set, events | events >> 4);
        // Nothing granted: Non-secure code sees zeros and changes nothing.
        assert_eq!(bank.read_reg(15 * 8 + 4, nsp).unwrap(), 0);
        bank.write_reg(15 * 8 + 4, 0x1f, AliasOp::Write, nsp)
            .unwrap();
        assert_eq!(rd(&**bank, 15 * 8 + 4) & 0x1f, FUNCSEL_SIO);
        assert_eq!(bank.read_reg(inte1, nsp).unwrap(), 0);
        // GPIO15 granted: its fields are Non-secure code's, its edges are
        // on IO_IRQ_BANK0_NS and in the Non-secure summary.
        bank.set_security(1 << 15, RequesterId::ANONYMOUS);
        assert_eq!(bank.read_reg(15 * 8 + 4, nsp).unwrap() & 0x1f, FUNCSEL_SIO);
        assert_eq!(bank.read_reg(14 * 8 + 4, nsp).unwrap(), 0);
        assert_eq!(bank.read_reg(inte1, nsp).unwrap(), events);
        bank.set_external(15, Some(true));
        bank.set_external(14, Some(true));
        assert!(ns1.high() && irq1.high());
        assert_eq!(rd(&**bank, 0x210), 1 << 14, "IRQSUMMARY_PROC1_SECURE0");
        assert_eq!(rd(&**bank, 0x218), 1 << 15, "IRQSUMMARY_PROC1_NONSECURE0");
        assert_eq!(bank.read_reg(0x210, nsp).unwrap(), 0);
        // Non-secure code acknowledges its pin and cannot touch GPIO14's.
        bank.write_reg(intr1, u32::MAX, AliasOp::Write, nsp)
            .unwrap();
        assert!(!ns1.high() && irq1.high());
        assert_eq!(rd(&**bank, intr1) & (0b1100 << 24), 0b1000 << 24);
        // Taking the grant back moves the pin to the Secure line.
        bank.set_external(15, Some(false));
        assert!(ns1.high());
        bank.set_security(0, RequesterId::ANONYMOUS);
        assert!(!ns1.high());
        assert_eq!(rd(&**bank, 0x210), 1 << 14 | 1 << 15);
        // FORCE_CORE_NS: the named core is Non-secure to the bank.
        let core1 = A.with_requester(RequesterId(12));
        bank.set_security(0, RequesterId(12));
        assert!(bank.non_secure(core1) && !bank.non_secure(A));
        assert_eq!(bank.read_reg(15 * 8 + 4, core1).unwrap(), 0);
    }

    #[test]
    fn an_edge_latches_for_the_core_that_enabled_it_until_intr_is_written() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let (irq0, irq1) = (probe(&io, "irq0"), probe(&io, "irq1"));
        sio_pin(bank, 15);
        // gpio_set_irq_enabled(15, GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE,
        // true) on core 1: acknowledge stale events, then set INTE.
        let events = 0b1100u32 << (4 * (15 % 8));
        let (intr1, inte1, ints1) = (INTR0 + 4, PROC1_INTE0 + 4, PROC1_INTS0 + 4);
        wr(&**bank, intr1, events);
        alias(&**bank, inte1, AliasOp::Set, events);
        assert!(!irq0.high() && !irq1.high());

        bank.set_external(15, Some(true));
        assert!(irq1.high(), "a rising edge, enabled for core 1");
        assert!(!irq0.high(), "and not for core 0");
        assert_eq!(rd(&**bank, ints1), 0b1000 << 28);
        assert_eq!(
            rd(&**bank, intr1) >> 28,
            0b1010,
            "edge high, and level high"
        );
        assert_eq!(rd(&**bank, 0x210), 1 << 15, "IRQSUMMARY_PROC1_SECURE0");
        assert_eq!(rd(&**bank, 0x218), 0, "IRQSUMMARY_PROC1_NONSECURE0");
        assert_eq!(rd(&**bank, 0x200), 0, "IRQSUMMARY_PROC0_SECURE0");

        // The handler's gpio_acknowledge_irq: a plain write of the events.
        wr(&**bank, intr1, 0b1000 << 28);
        assert!(!irq1.high());
        assert_eq!(rd(&**bank, intr1) >> 28, 0b0010, "the level bit is live");

        // The falling edge, acknowledged the other way the SDK can spell it.
        bank.set_external(15, Some(false));
        assert!(irq1.high());
        assert_eq!(rd(&**bank, ints1), 0b0100 << 28);
        alias(&**bank, intr1, AliasOp::Clear, 0b0100 << 28);
        assert!(!irq1.high());
        assert_eq!(rd(&**bank, intr1) >> 28, 0b0001);
    }

    #[test]
    fn a_level_interrupt_follows_the_pin_and_a_forced_one_does_not() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        let irq0 = probe(&io, "irq0");
        sio_pin(bank, 0);
        wr(&**bank, PROC0_INTE0, 0b0010);
        assert!(!irq0.high());
        bank.set_external(0, Some(true));
        assert!(irq0.high());
        wr(&**bank, INTR0, 0xf);
        assert!(irq0.high(), "§9.5: the level interrupts are not latched");
        bank.set_external(0, Some(false));
        assert!(!irq0.high());
        // IRQOVER = invert: the detectors now see a high.
        wr(&**bank, CTRL, FUNCSEL_SIO | 1 << 28);
        assert!(irq0.high());
        assert_eq!(rd(&**bank, 0) & STATUS_IRQTOPROC, STATUS_IRQTOPROC);
        wr(&**bank, CTRL, FUNCSEL_SIO);
        wr(&**bank, PROC0_INTE0, 0);
        assert!(!irq0.high());
        wr(&**bank, PROC0_INTF0, 0b0100 << 4);
        assert!(irq0.high());
        assert_eq!(rd(&**bank, PROC0_INTS0), 0b0100 << 4);
    }

    #[test]
    fn pins_the_package_lacks_are_storage() {
        let io = io_bank0::with_pins(30);
        let bank = io.bank();
        wr(&**bank, 47 * 8 + CTRL, 0xffff_ffff);
        assert_eq!(rd(&**bank, 47 * 8 + CTRL), CTRL_MASK);
        assert_eq!(rd(&**bank, 47 * 8), 0);
        assert_eq!(rd(&**bank, INTR0 + 5 * 4), 0, "no level-low event either");
        assert_eq!(rd(&**bank, INTR0 + 3 * 4) >> 24, 0, "GPIO30 and GPIO31");
        assert_eq!(rd(&**bank, INTR0 + 3 * 4) & 0xff_ffff, 0x11_1111);
        assert!(Device::connect(&io, "gpio30", dummy()).is_err());
    }

    fn dummy() -> WireSource {
        let id = WireId::new(9);
        WireSource::new(
            crate::core::wire::Wire::builder().source(id).build_shared(),
            id,
        )
    }

    #[test]
    fn the_qspi_bank_has_one_word_of_everything() {
        let io = io_qspi::build();
        let bank = io.bank();
        let irq0 = probe(&io, "irq0");
        // SS (pin 3): pulled up, input on, readable while isolated.
        assert_eq!(bank.inputs(A), 1 << 3 | 1 << 6 | 1 << 7);
        assert_eq!(rd(&**bank, 0x18) & STATUS_INFROMPAD, STATUS_INFROMPAD);
        assert_eq!(rd(&**bank, 0x1c), FUNCSEL_NULL);
        assert_eq!(rd(&**bank, 0x218) & 0xf000, 0x2000, "INTR: SS level high");
        // A BOOTSEL button pulls SS low.
        wr(&**bank, 0x21c, 0b0100 << 12);
        let ss = Device::sink(&io, "ss", &[WireId::new(1)]).expect("ss is a pin");
        ss.sink.set_level(WireId::new(1), ss.line, Level::Low);
        assert_eq!(bank.inputs(A) & (1 << 3), 0);
        assert!(irq0.high());
        assert_eq!(rd(&**bank, 0x224), 0b0100 << 12, "PROC0_INTS");
        assert_eq!(rd(&**bank, 0x200), 1 << 3, "IRQSUMMARY_PROC0_SECURE");
        wr(&**bank, 0x218, 0b0100 << 12);
        assert!(!irq0.high());
        assert!(Device::sink(&io, "gpio0", &[]).is_none());
    }

    #[test]
    fn a_reset_samples_the_pins_without_making_edges() {
        let io = io_qspi::build();
        let bank = io.bank();
        wr(&**bank, 0x1c, 0);
        Device::reset(&io, ResetKind::Cold);
        assert_eq!(rd(&**bank, 0x1c), FUNCSEL_NULL);
        assert_eq!(bank.inputs(A) & (1 << 3), 1 << 3);
        assert_eq!(rd(&**bank, 0x218) & 0xcccc_cccc, 0, "no edge was latched");
    }

    fn busy(io: &IoBank) {
        let bank = io.bank();
        let n = bank.pins() - 1;
        sio_pin(bank, n);
        sio_pin(bank, 1);
        bank.pad_write(1, AliasOp::Set, PAD_PUE | PAD_ISO);
        set(bank, SioWord::Oe, n, true);
        set(bank, SioWord::Out, n, true);
        wr(&**bank, CTRL, FUNCSEL_SIO | 1 << 16);
        let groups = bank.shape().groups as u64;
        let intr = IRQ_BASE + bank.shape().summary_words as u64 * 24;
        // An edge on pin 1, enabled for processor 0; a forced one for 1.
        bank.set_external(1, Some(true));
        wr(&**bank, intr + 4 * groups, 0x0000_00c0);
        wr(&**bank, intr + 4 * groups * 5, 0x0000_0100);
    }

    #[test]
    fn both_classes_round_trip_a_snapshot() {
        for build in [|| io_bank0::with_pins(30), io_qspi::build] {
            let saved = build();
            busy(&saved);
            let restored = build();
            let pin = probe(&restored, "irq0");
            crate::dev::rp2::round_trip(&saved, &restored);
            assert!(saved.bank().snapshot_eq(restored.bank()));
            assert!(!restored.bank().snapshot_eq(build().bank()));
            assert!(pin.high(), "the restored edge is driven out again");
        }
    }

    /// `wire io_bank0.<from> -> io_bank0.<to>`.
    fn jumper(io: &IoBank, ids: &crate::core::wire::WireIdAllocator, from: &str, to: &str) {
        let id = ids.alloc();
        let back = Device::sink(io, to, &[id]).expect("a pin is an input");
        let wire = crate::core::wire::Wire::builder()
            .source(id)
            .sink(back.sink, back.line)
            .build_shared();
        Device::connect(io, from, WireSource::new(wire, id)).expect("and an output");
    }

    /// What a pin reads is derived from the wires, and while a machine is
    /// being restored the wires are still the old machine's. Restoring the
    /// bank drives its own pins again, each drive reaches any pin jumpered
    /// to it, and each delivery samples every pin: GP2 arriving on GP3 found
    /// GP12 at the level the *restoring* machine had there, against restored
    /// state that said otherwise, and latched a falling edge into `INTR`
    /// that the saved machine never saw.
    ///
    /// The round-trip test above did not see it because neither of its
    /// banks has a pin wired back into itself: nothing is delivered to the
    /// bank while it loads.
    #[test]
    fn a_snapshot_restores_over_jumpered_pins_without_making_edges() {
        let ids = crate::core::wire::WireIdAllocator::new();
        let build = || {
            let io = io_bank0::with_pins(30);
            jumper(&io, &ids, "gpio2", "gpio3");
            jumper(&io, &ids, "gpio6", "gpio12");
            for n in [2, 3, 6, 12] {
                sio_pin(io.bank(), n);
            }
            io
        };
        let intr = IRQ_BASE + Shape::BANK0.summary_words as u64 * 24;
        let edges =
            |io: &IoBank| [0u64, 4, 8, 12].map(|g| rd(&**io.bank(), intr + g) & 0xcccc_cccc);

        let saved = build();
        let bank = saved.bank();
        for n in [2, 6] {
            set(bank, SioWord::Oe, n, true);
            set(bank, SioWord::Out, n, true);
        }
        assert!(bank.pin_level(3) && bank.pin_level(12));
        // The rising edges that made, acknowledged.
        for g in [0u64, 4, 8, 12] {
            wr(&**bank, intr + g, 0xffff_ffff);
        }
        assert_eq!(edges(&saved), [0; 4]);

        // Into a bank whose jumpered pins are all low.
        let restored = build();
        assert!(!restored.bank().pin_level(12));
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(edges(&restored), [0; 4], "no edge happened");
        assert!(saved.bank().snapshot_eq(restored.bank()));
        assert!(restored.bank().pin_level(3) && restored.bank().pin_level(12));

        // And it is sampling again: an edge now is an edge.
        set(restored.bank(), SioWord::Out, 6, false);
        assert!(!restored.bank().pin_level(12));
        assert_eq!(
            edges(&restored),
            [0x0400_0000, 0x0004_0000, 0, 0],
            "GP6 fell, and GP12 with it"
        );

        // The same with the pads block restored first, which writes its
        // registers into the bank before the bank's own state arrives.
        let pads_of = |io: &IoBank| {
            use crate::dev::rp2::pads::{Pads, Variant};
            let pads = Pads::build(Variant::Bank0);
            assert!(pads.attach(Arc::clone(io.bank())));
            pads
        };
        let (saved_pads, again) = (pads_of(&saved), build());
        let again_pads = pads_of(&again);
        crate::dev::rp2::round_trip(&saved_pads, &again_pads);
        crate::dev::rp2::round_trip(&saved, &again);
        assert_eq!(edges(&again), [0; 4], "nor in this order");
        assert!(saved.bank().snapshot_eq(again.bank()));
    }

    #[test]
    fn both_classes_construct_through_the_registry() {
        let mut registry = crate::core::Registry::new();
        crate::dev::rp2::register(&mut registry).unwrap();
        for (class, region) in [("rp.io-bank0", "io_bank0"), ("rp.io-qspi", "io_qspi")] {
            let dev = registry
                .create(class, &crate::core::props::Props::new())
                .unwrap();
            assert_eq!(dev.class().name, class);
            let regs = dev.region("regs").unwrap();
            assert_eq!(regs.name(), region);
            assert_eq!(regs.len(), BLOCK_BYTES);
            assert!(dev.export(PIN_BANK).is_some());
        }
        let wide = crate::core::props::Props::new().with("pins", 48u64);
        let io = io_bank0::new(&wide).unwrap();
        assert_eq!(io.bank().pins(), 48);
        assert!(io_bank0::new(&crate::core::props::Props::new().with("pins", 49u64)).is_err());
    }
}
