//! The 8080 interface as **pins**: `CSX`, `D/CX`, `WRX`, `RDX` and `D[n:0]` as
//! wires, for a board that drives the panel from GPIO rather than from an
//! external memory controller.
//!
//! A part without an FMC/FSMC — an STM32F205 in LQFP64, which is what the
//! KeepKey carries (DS6329 Table 2 gives that package no FSMC) — still talks to
//! an 8080 panel; its firmware toggles the lines itself. [`Pins`] is the front
//! end that turns those edges into the same [`I8080Slave`] calls the
//! memory-mapped [`Port`](super::Port) makes, so a panel model is written once
//! and sits behind either.
//!
//! # What an edge does
//!
//! From the 8080-series control-pin table — Sitronix ST7789V v1.0's MCU
//! parallel interface section and Solomon SSD1322 Rev 1.2 §8.1.2, Table 8-3,
//! which agree:
//!
//! | Edge | With `CSX` low | Effect |
//! | --- | --- | --- |
//! | `WRX` ↑ | yes | one [`I8080Slave::write`] of `D[n:0]` as they stand, `D/CX` as it stands |
//! | `RDX` ↓ | yes | one [`I8080Slave::read`]; the part drives `D[n:0]` with the answer |
//! | `RDX` ↑ or `CSX` ↑ | — | the part lets go of `D[n:0]` |
//!
//! The SSD1322 names the rising edge of `RD#` as the *host's* latch; the part's
//! output is valid from the falling edge on (`tACC` after it), and the read is
//! acted on there so the data lines hold the answer for the whole low phase,
//! which is when a GPIO port samples them.
//!
//! An edge with `CSX` high does nothing: the part is not selected. An unwired
//! `CSX` reads low, which is what a board that ties it to ground does.
//!
//! # The data lines go both ways
//!
//! `D[n:0]` are inputs for a write and outputs for a read, so a board wires
//! each one twice, the way the I²C lines and a keypad matrix are wired — once
//! from the GPIO pad into the panel, once back into the port's input — and
//! gives the net a pull so it **resolves** (`NetMode::Resolved`):
//!
//! ```text
//!   wire gpioa.p0 -> lcd.d0 { pull = "up" }
//!   wire lcd.d0   -> gpioa.in0
//! ```
//!
//! Outside a read the panel presents high impedance, so the port's push-pull
//! output decides the line; during one the port is an input and the panel's
//! strong drive does. A level the panel itself drove is never taken for a
//! level somebody else drove: on a per-sink net the wire delivers each driver's
//! own level, and the sample at a `WRX` edge must be the host's, so events from
//! the panel's own output are not sampled.
//!
//! The control lines want a pull too, for a reason that has nothing to do with
//! direction: a GPIO pin is an input out of reset, and on a net with no pull
//! that reads low, so the first `MODER` write that makes `WRX` an output
//! driving high is a rising edge — a strobe the firmware never meant.
//! `{ pull = "up" }` is the board's resistor, and it is what the hardware has
//! for the same reason.
//!
//! # Timing
//!
//! Not checked (`tWC`, `tDST`, `tAS`…). A store that moves `D` and raises `WRX`
//! in one go latches whatever the data nets hold when the `WRX` edge reaches
//! the part — the port updates its pins one at a time — which is a setup-time
//! violation on silicon and undefined there; firmware that respects `tDST`
//! writes the data first and sees no difference.
//!
//! # Locking
//!
//! The pin state is a [`LockRank::WIRE`] lock held only to update levels and
//! decide what an edge means. It is released before the slave is called and
//! before any data line is driven, because both re-enter: the slave takes its
//! own `DEVICE` lock, and driving a line delivers into the GPIO port.

use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use super::{BusWidth, I8080Slave};
use crate::core::device::SinkPin;
use crate::core::error::Result;
use crate::core::state::{Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Drive, Level, WireId, WireSink, WireSource};

/// The pin names a machine description writes, and the wire lines they map to.
pub mod pin {
    // Numbered past the SPI (0-2), I²C (0-1) and the panels' own control
    // lines (16-17), so one device can host this front end beside any of them
    // without two of its sinks answering to one line.

    /// Chip select, active low.
    pub const CSX: u32 = 32;
    /// Data/command select: low is a command, high a parameter or data.
    pub const DCX: u32 = 33;
    /// Write strobe: the part latches on the rising edge.
    pub const WRX: u32 = 34;
    /// Read strobe: the part drives the data lines while it is low.
    pub const RDX: u32 = 35;
    /// `D0`'s line; `D{n}` is `D0 + n`.
    pub const D0: u32 = 40;

    /// The name for [`CSX`].
    pub const CSX_NAME: &str = "csx";
    /// The name for [`DCX`].
    pub const DCX_NAME: &str = "dcx";
    /// The name for [`WRX`].
    pub const WRX_NAME: &str = "wrx";
    /// The name for [`RDX`].
    pub const RDX_NAME: &str = "rdx";
    /// The prefix of the data-line names: `d0` … `d15`.
    pub const DATA_PREFIX: &str = "d";

    /// The line for a pin `name`, on a bus `bits` data lines wide.
    #[must_use]
    pub fn line_of(name: &str, bits: u32) -> Option<u32> {
        match name {
            CSX_NAME => Some(CSX),
            DCX_NAME => Some(DCX),
            WRX_NAME => Some(WRX),
            RDX_NAME => Some(RDX),
            _ => data_index(name, bits).map(|n| D0 + n),
        }
    }

    /// Which data line `name` is, on a bus `bits` wide.
    #[must_use]
    pub fn data_index(name: &str, bits: u32) -> Option<u32> {
        let digits = name.strip_prefix(DATA_PREFIX)?;
        // `d01` is not a spelling anybody writes, and accepting it would make
        // two names for one pin.
        if digits.is_empty() || (digits.len() > 1 && digits.starts_with('0')) {
            return None;
        }
        let n: u32 = digits.parse().ok()?;
        (n < bits).then_some(n)
    }
}

/// The levels the front end has seen, and what it is driving.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Lines {
    /// `CSX`. Low selects.
    csx: bool,
    /// `D/CX`. High is data.
    dcx: bool,
    /// `WRX`. Idles high.
    wrx: bool,
    /// `RDX`. Idles high.
    rdx: bool,
    /// What the host is presenting on `D[n:0]`, one bit per line.
    data: u16,
    /// What the part is driving onto `D[n:0]` during a read, if it is.
    driving: Option<u16>,
}

impl Lines {
    /// Power-on: an unwired `CSX` is tied low, both strobes idle high, the data
    /// lines float low, and the part drives nothing.
    const fn new() -> Lines {
        Lines {
            csx: false,
            dcx: false,
            wrx: true,
            rdx: true,
            data: 0,
            driving: None,
        }
    }
}

/// What an edge asks of the slave, decided under the lock and done after it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Strobe {
    Write { dcx: bool, data: u16 },
    Read { dcx: bool },
    Release,
}

/// A panel's 8080 pins: the GPIO front end of [`crate::bus::i8080`].
///
/// Wrap one around the same `Arc<dyn I8080Slave>` a [`Port`](super::Port)
/// would take and forward the device's `sink`, `connect` and `announce` for
/// the pin names in [`pin`] to [`Pins::port_sink`], [`Pins::connect_port`] and
/// [`Pins::announce_port`]. See the module docs for the edges.
pub struct Pins {
    slave: Arc<dyn I8080Slave>,
    width: BusWidth,
    lines: Mutex<Lines>,
    /// The data outputs, one per line, connected at realize time.
    outputs: Mutex<Vec<Option<WireSource>>>,
    /// Every input pin handed out. A net holds its sinks weakly
    /// (`core::device`), so this is the strong half.
    sinks: Mutex<Vec<Arc<PinSink>>>,
}

impl fmt::Debug for Pins {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Pins")
            .field("width", &self.width)
            .field("lines", &*self.lines.lock())
            .finish_non_exhaustive()
    }
}

impl Pins {
    /// The encoded length of [`Pins::save`]: four levels, the data lines, and
    /// the read in progress.
    pub const SAVED_LEN: usize = 1 + 2 + 1 + 2;

    /// Pins for `slave`, `width` data lines wide.
    #[must_use]
    pub fn new(slave: Arc<dyn I8080Slave>, width: BusWidth) -> Pins {
        Pins {
            slave,
            width,
            lines: Mutex::with_rank(LockRank::WIRE, Lines::new()),
            outputs: Mutex::with_rank(LockRank::WIRE, alloc::vec![None; bits(width) as usize]),
            sinks: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        }
    }

    /// How many data lines there are.
    #[must_use]
    pub const fn width(&self) -> BusWidth {
        self.width
    }

    /// Whether `name` is one of these pins.
    #[must_use]
    pub fn is_port(&self, name: &str) -> bool {
        pin::line_of(name, bits(self.width)).is_some()
    }

    /// A sink for the input pin `name`, for
    /// [`Device::sink`](crate::core::device::Device::sink), or `None` for a
    /// name that is not one of these pins.
    #[must_use]
    pub fn port_sink(self: &Arc<Self>, name: &str) -> Option<SinkPin> {
        let line = pin::line_of(name, bits(self.width))?;
        Some(SinkPin {
            sink: self.sink(line),
            line,
        })
    }

    /// A sink for `line`, kept here as well because a net holds it weakly.
    #[must_use]
    pub fn sink(self: &Arc<Self>, line: u32) -> Arc<dyn WireSink> {
        let pin = Arc::new(PinSink {
            pins: Arc::downgrade(self),
            line,
        });
        self.sinks.lock().push(Arc::clone(&pin));
        pin as Arc<dyn WireSink>
    }

    /// Connect the output half of data pin `name`. `false` if `name` is not
    /// a data pin of this bus, so the device can report its own error.
    pub fn connect_port(&self, name: &str, source: WireSource) -> bool {
        let Some(n) = pin::data_index(name, bits(self.width)) else {
            return false;
        };
        if let Some(slot) = self.outputs.lock().get_mut(n as usize) {
            *slot = Some(source);
        }
        self.publish();
        true
    }

    /// The realize sweep's re-drive, for any of these pins.
    pub fn announce_port(&self, name: &str) {
        if pin::data_index(name, bits(self.width)).is_some() {
            self.publish();
        }
    }

    /// One input line moved. `src` is the driver that moved it.
    ///
    /// Public so a test or an embedder can drive the pins without a wire;
    /// `src` is then any id that is not one of this front end's outputs.
    pub fn drive(&self, src: WireId, line: u32, level: Level) {
        let high = level.is_high();
        // A level we drove ourselves is not the host's: see the module docs,
        // *The data lines go both ways*. Decided before the line lock is
        // taken, since both locks share a rank.
        let ours = line >= pin::D0
            && self
                .outputs
                .lock()
                .get((line - pin::D0) as usize)
                .and_then(|o| o.as_ref().map(WireSource::id))
                == Some(src);
        let strobe = {
            let mut lines = self.lines.lock();
            match line {
                pin::CSX => {
                    let was = lines.csx;
                    lines.csx = high;
                    // Deselecting ends a read: the part's outputs are enabled
                    // only while it is selected.
                    (high && !was && lines.driving.take().is_some()).then_some(Strobe::Release)
                }
                pin::DCX => {
                    lines.dcx = high;
                    None
                }
                pin::WRX => {
                    let rose = high && !lines.wrx;
                    lines.wrx = high;
                    (rose && !lines.csx).then(|| Strobe::Write {
                        dcx: lines.dcx,
                        data: lines.data & self.width.mask(),
                    })
                }
                pin::RDX => {
                    let was = lines.rdx;
                    lines.rdx = high;
                    if was && !high && !lines.csx {
                        Some(Strobe::Read { dcx: lines.dcx })
                    } else if high && !was && lines.driving.take().is_some() {
                        Some(Strobe::Release)
                    } else {
                        None
                    }
                }
                _ => {
                    let n = line.wrapping_sub(pin::D0);
                    if n >= bits(self.width) {
                        return;
                    }
                    if !ours {
                        if high {
                            lines.data |= 1 << n;
                        } else {
                            lines.data &= !(1 << n);
                        }
                    }
                    None
                }
            }
        };
        match strobe {
            None => {}
            Some(Strobe::Write { dcx, data }) => self.slave.write(dcx, data),
            Some(Strobe::Read { dcx }) => {
                let value = self.slave.read(dcx) & self.width.mask();
                {
                    let mut lines = self.lines.lock();
                    // Only if the strobe is still low: a re-entrant release
                    // while the slave answered wins.
                    if !lines.rdx && !lines.csx {
                        lines.driving = Some(value);
                    }
                }
                self.publish();
            }
            Some(Strobe::Release) => self.publish(),
        }
    }

    /// What the part is driving onto the data lines, if it is.
    #[must_use]
    pub fn driving(&self) -> Option<u16> {
        self.lines.lock().driving
    }

    /// What the host is presenting on the data lines.
    #[must_use]
    pub fn data_in(&self) -> u16 {
        self.lines.lock().data
    }

    /// Put every data output where the state says: the read value, or high
    /// impedance.
    fn publish(&self) {
        let driving = self.lines.lock().driving;
        // Cloned out and the lock released: driving re-enters every sink on
        // the net, possibly this front end's own.
        let outputs: Vec<Option<WireSource>> = self.outputs.lock().clone();
        for (n, out) in outputs.iter().enumerate() {
            let Some(out) = out else { continue };
            let drive = match driving {
                Some(value) => Drive::strong(Level::from_bool(value & (1 << n) != 0)),
                None => Drive::HiZ,
            };
            out.drive(drive);
        }
    }

    /// Reset: the part stops driving. The input levels are other devices'
    /// and stay as they were.
    pub fn reset(&self) {
        self.lines.lock().driving = None;
        self.publish();
    }

    /// Append the front end's state: [`Pins::SAVED_LEN`] bytes.
    ///
    /// The input levels are saved although other devices drive them, because
    /// an edge is a change from the last level seen: a restore that forgot
    /// `WRX` was low would miss the rising edge the next store makes.
    ///
    /// # Errors
    ///
    /// Whatever the sink reports.
    pub fn save(&self, w: &mut impl Sink) -> Result<()> {
        let lines = *self.lines.lock();
        write_lines(w, &lines)
    }

    /// Append the state of a front end that has seen nothing: what a snapshot
    /// migration writes for a device that had no pins before.
    ///
    /// # Errors
    ///
    /// Whatever the sink reports.
    pub fn save_fresh(w: &mut impl Sink) -> Result<()> {
        write_lines(w, &Lines::new())
    }

    /// Restore what [`Pins::save`] wrote, and re-drive the data lines.
    ///
    /// # Errors
    ///
    /// Whatever the source reports.
    pub fn load<'a>(&self, r: &mut impl Source<'a>) -> Result<()> {
        let flags = r.read_u8()?;
        let data = r.read_u16()?;
        let reading = r.read_bool()?;
        let value = r.read_u16()?;
        *self.lines.lock() = Lines {
            csx: flags & 1 != 0,
            dcx: flags & 2 != 0,
            wrx: flags & 4 != 0,
            rdx: flags & 8 != 0,
            data,
            driving: reading.then_some(value & self.width.mask()),
        };
        self.publish();
        Ok(())
    }
}

/// The encoding [`Pins::save`] and [`Pins::save_fresh`] share.
fn write_lines(w: &mut impl Sink, lines: &Lines) -> Result<()> {
    let flags = u8::from(lines.csx)
        | (u8::from(lines.dcx) << 1)
        | (u8::from(lines.wrx) << 2)
        | (u8::from(lines.rdx) << 3);
    w.write_u8(flags)?;
    w.write_u16(lines.data)?;
    w.write_bool(lines.driving.is_some())?;
    w.write_u16(lines.driving.unwrap_or(0))
}

/// How many data lines a width has.
const fn bits(width: BusWidth) -> u32 {
    width.bytes() as u32 * 8
}

/// One pin of a [`Pins`], as the wire graph sees it. Holds the pins weakly:
/// they hold this strongly, and a cycle would never drop.
struct PinSink {
    pins: Weak<Pins>,
    line: u32,
}

impl fmt::Debug for PinSink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PinSink").field("line", &self.line).finish()
    }
}

impl WireSink for PinSink {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        if let Some(pins) = self.pins.upgrade() {
            pins.drive(src, self.line, level);
        }
    }
}
