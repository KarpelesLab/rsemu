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
//!    output enable for the pin. Every other function presents nothing, so a
//!    pin handed to a peripheral that does not route itself here — a UART, a
//!    PWM slice — is simply not driven.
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
//!    for a pull, or Hi-Z. On a net that resolves itself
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
//! processor's `INTS`.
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
//!   peripheral's output, not the bank's state: they are not in the bank's
//!   snapshot and survive its reset, and the peripheral drives them again
//!   when it is restored.
//! * **Reading.** [`PinBank::inputs_now`] is every pin's input after
//!   `INOVER` — what a peripheral sees whatever function is selected (§9.8).
//! * **Watching.** A [`PinClient`] registered with [`PinBank::watch`] is told
//!   when an input in its mask changed level, so nothing polls, and is told
//!   before and after a `GPIOn_CTRL` write (the mux may have moved a pin to
//!   or from its function: [`PinFunction::selected`] says which pins it has)
//!   so that a lazily advanced peripheral can catch up before its output is
//!   switched through. Every hook is called with **no lock of the bank's
//!   held**; a client may call back into the bank.
//!
//! # Not modelled
//!
//! * Peripheral functions that have not claimed theirs, as above.
//! * The Non-secure half: `IRQSUMMARY_*_NONSECURE` read zero and every pin
//!   reports in the Secure summary, as with `ACCESSCTRL.GPIO_NSMASK` at its
//!   reset value. There are no `*_NS` interrupt outputs.
//! * Dormant wake: `DORMANT_WAKE_INTE/INTF/INTS` behave as registers and wake
//!   nothing.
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
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Drive, FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::rp2::alias::{AliasOp, Aliased, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::Instance;
use crate::machine::validate::port_index;

/// The handle an IO block publishes for `rp.pads` and `rp.sio` to hold: its
/// [`PinBank`], as an [`Export::Opaque`]. An id of this module's own, outside
/// the range `core` allocates from.
pub const PIN_BANK: ExportId = ExportId(0x5210);

/// The most pins a bank decodes: Bank 0 on the QFN-80 package.
pub const MAX_PINS: usize = 48;

/// The most `INTR`/`INTE`/`INTF`/`INTS` words a bank has: eight pins a word.
const MAX_GROUPS: usize = MAX_PINS / 8;

/// `FUNCSEL` for the SIO.
pub const FUNCSEL_SIO: u32 = 5;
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
}

impl PinFunction {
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
    /// current again.
    fn after_mux_change(&self) {}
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

    /// What pad `n` presents to its net.
    fn drive(&self, n: usize, held: Option<bool>) -> Drive {
        let latch = self.latch[n];
        if latch & L_OE != 0 {
            return Drive::strong(Level::from_bool(latch & L_OUT != 0));
        }
        if let Some(level) = held {
            return Drive::strong(Level::from_bool(level));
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

    fn irq_lines(&self, groups: usize, pins: usize) -> [bool; 2] {
        [0, 1].map(|dest| (0..groups).any(|g| self.ints(dest, g, pins) != 0))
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
    irq_driven: [Option<bool>; 2],
    /// The peripheral functions devices have claimed. Their words are those
    /// devices' outputs, so this is not guest state of the bank's.
    ports: Vec<Arc<PinFunction>>,
}

impl Inner {
    /// Tell every claimed function which pins select it.
    fn reselect(&self, pins: usize) {
        for port in &self.ports {
            let mut mask = 0u64;
            for (n, ctrl) in self.state.ctrl.iter().enumerate().take(pins) {
                if ctrl & 0x1f == port.funcsel {
                    mask |= 1 << n;
                }
            }
            port.selected.store(mask, Ordering::Release);
        }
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
}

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
    /// `irq0`, `irq1`.
    irq: Mutex<[Option<WireSource>; 2]>,
    outside: Outside,
    /// The peripherals watching the pins. Cloned out before any is called.
    watches: Mutex<Vec<Watch>>,
    /// The IO block's `RESETS` line. The pads' line is `rp.pads`' own.
    io_reset: ResetInput,
    /// Set from [`PinBank::load`] to [`PinBank::after_load`]: the pins are
    /// not sampled while the machine around the bank is being restored. See
    /// [`PinBank::load`].
    restoring: AtomicBool,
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
                    irq_driven: [None; 2],
                    ports: Vec::new(),
                },
            ),
            out: Mutex::with_rank(LockRank::WIRE, (0..MAX_PINS).map(|_| None).collect()),
            resolved: AtomicU64::new(0),
            irq: Mutex::with_rank(LockRank::LEAF, [None, None]),
            outside: Outside::default(),
            watches: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            io_reset: ResetInput::new(),
            restoring: AtomicBool::new(false),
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
        let (changed, drives) = {
            let mut guard = self.inner.lock();
            let inner = &mut *guard;
            inner.state.update_latches(self.pins, &inner.ports);
            let mut changed = core::mem::take(&mut inner.dirty) & self.pin_mask();
            for n in 0..self.pins {
                let bit = 1u64 << n;
                let hand = (held & bit != 0).then_some(held_level & bit != 0);
                let drive = inner.state.drive(n, hand);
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

        let mut todo: [Option<bool>; 2] = [None; 2];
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
            let lines = inner.state.irq_lines(self.shape.groups, self.pins);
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
        let port = Arc::new(PinFunction {
            funcsel,
            out: AtomicU64::new(0),
            oe: AtomicU64::new(0),
            selected: AtomicU64::new(0),
        });
        inner.ports.push(Arc::clone(&port));
        inner.reselect(self.pins);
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

    /// Every pin's input after its input enable and `INOVER`, as last
    /// sampled: what a peripheral function reads. Unlike
    /// [`PinBank::inputs`] this never samples, so it is safe from inside a
    /// [`PinClient`] hook.
    #[must_use]
    pub fn inputs_now(&self) -> u64 {
        self.inner.lock().state.to_peri
    }

    /// Before a guest read of anything a pin's level shows through: a net
    /// that resolves itself can move without this bank being told, when no
    /// wire runs back into the pin.
    fn poll(&self, attrs: MemAttrs) {
        if !attrs.debug && self.resolved.load(Ordering::Acquire) != 0 {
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
        {
            let mut inner = self.inner.lock();
            let old = u32::from(inner.state.pad[n]);
            inner.state.pad[n] = (op.apply(old, wdata) & PAD_MASK) as u16;
        }
        self.refresh(true);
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
        self.refresh(true);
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
        self.announce_pin(n);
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
            inner.irq_driven = [None; 2];
            inner.reselect(self.pins);
        }
        self.refresh(false);
        for watch in self.watchers() {
            if let Some(client) = watch.client.upgrade() {
                client.after_mux_change();
            }
        }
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
            inner.reselect(self.pins);
        }
        self.refresh(false);
        for watch in &watchers {
            if let Some(client) = watch.client.upgrade() {
                client.after_mux_change();
            }
        }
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
        }
        self.refresh(true);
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
        ] {
            w.write_u64(word)?;
        }
        for dest in 0..3 {
            for group in 0..groups {
                w.write_u32(state.inte[dest][group])?;
                w.write_u32(state.intf[dest][group])?;
            }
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
        for dest in 0..3 {
            for group in 0..groups {
                state.inte[dest][group] = r.read_u32()?;
                state.intf[dest][group] = r.read_u32()?;
            }
        }
        let held = self.outside.held.load(Ordering::Acquire);
        let held_level = self.outside.held_level.load(Ordering::Acquire);
        let (drives, lines) = {
            let mut inner = self.inner.lock();
            inner.state = state;
            inner.reselect(self.pins);
            for n in 0..self.pins {
                let bit = 1u64 << n;
                let hand = (held & bit != 0).then_some(held_level & bit != 0);
                inner.driven[n] = inner.state.drive(n, hand);
            }
            inner.dirty = 0;
            let lines = inner.state.irq_lines(groups, self.pins);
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
        self.restoring.store(false, Ordering::Release);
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
        let (decoded, groups, words) = (
            self.shape.decoded,
            self.shape.groups,
            self.shape.summary_words,
        );
        if offset < (decoded as u64) * 8 {
            let n = (offset / 8) as usize;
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
            if rest >= words {
                // Non-secure: no pin is assigned to it.
                return Ok(0);
            }
            return Ok((state.summary(dest, groups, self.pins) >> (32 * rest)) as u32);
        }
        index -= 3 * 2 * words;
        if index < groups {
            return Ok(state.intr(index, self.pins));
        }
        index -= groups;
        let (dest, rest) = (index / (3 * groups), index % (3 * groups));
        if dest >= 3 {
            return Ok(0);
        }
        let group = rest % groups;
        Ok(match rest / groups {
            0 => state.inte[dest][group],
            1 => state.intf[dest][group],
            _ => state.ints(dest, group, self.pins),
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, _attrs: MemAttrs) -> MemResult {
        let (decoded, groups, words) = (
            self.shape.decoded,
            self.shape.groups,
            self.shape.summary_words,
        );
        if offset < (decoded as u64) * 8 {
            if offset.is_multiple_of(8) {
                return Ok(());
            }
            // The mux may move a pin between functions: let whoever drives
            // one bring its output up to date first, and tell it afterwards.
            let watchers = self.watchers();
            for watch in &watchers {
                if let Some(client) = watch.client.upgrade() {
                    client.before_mux_change();
                }
            }
            {
                let mut inner = self.inner.lock();
                let n = (offset / 8) as usize;
                inner.state.ctrl[n] = op.apply(inner.state.ctrl[n], wdata) & CTRL_MASK;
                inner.reselect(self.pins);
            }
            self.refresh(true);
            for watch in &watchers {
                if let Some(client) = watch.client.upgrade() {
                    client.after_mux_change();
                }
            }
            return Ok(());
        }
        {
            let mut inner = self.inner.lock();
            let state = &mut inner.state;
            if offset >= IRQ_BASE {
                let index = ((offset - IRQ_BASE) / 4) as usize;
                let Some(index) = index.checked_sub(3 * 2 * words) else {
                    return Ok(());
                };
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
                        let events = wdata >> (k * 4);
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
                    *slot = op.apply(*slot, wdata);
                }
            } else {
                return Ok(());
            }
        }
        self.refresh(true);
        Ok(())
    }

    fn held_in_reset(&self) -> bool {
        self.io_reset.held()
    }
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
        port_index(port, "irq", 2).map(|n| n as usize)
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

impl Instance for IoBank {}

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

    pub(crate) const A: MemAttrs = MemAttrs::DEFAULT;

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
        assert_eq!(*recorder.mux.lock(), ["before", "after", "before", "after"]);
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
