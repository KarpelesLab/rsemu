//! A Solomon Systech SSD16xx-class controller: the black-and-white e-paper
//! panel on the far end of an SPI bus.
//!
//! An e-paper module is a **smart panel** like the
//! [`ssd1306`](crate::dev::solomon::ssd1306) — the picture lives in the
//! controller, the guest sends it a byte at a time — with one difference that
//! decides the shape of this model: **writing display RAM changes nothing a
//! viewer sees**. The glass holds the last picture it was driven to, with or
//! without power, until the guest asks for an *update*; only then does the
//! black-and-white RAM go on the glass, and the part holds its `BUSY` pin high
//! for as long as that takes. So this device has two pictures — the RAM the
//! guest is filling and the frame the glass shows — and
//! [`Panel::generation`] counts updates, not RAM writes.
//!
//! # Sources
//!
//! The model was first written from the command sequence a driver for such a
//! panel issues — which opcodes it sends, with how many parameters, what it
//! reads back and what it expects there — and that behaviour is confirmed
//! against the real part. It was then cross-checked against Solomon
//! Systech's own data sheets:
//!
//! * **SSD1683** Rev 1.0 (Jan 2021), 400 source × 300 gate — the default
//!   geometry here;
//! * **SSD1680** Rev 1.4 (Apr 2021), 176 × 296;
//! * **SSD1681** Rev 0.13 (Jun 2019), 200 × 200.
//!
//! Section and table numbers below are the SSD1683's unless another part is
//! named; the three command tables (Table 7-1 in each) agree on every command
//! this model interprets except where a known difference says otherwise.
//! What the cross-check confirmed:
//!
//! * 4-wire SPI, MSB first, `D/C̅` low for a command and high for its
//!   parameters and for read data (§6.1.2, Table 6-2, Figures 6-1 and 6-2).
//! * Two one-bit-per-pixel RAMs, `24h` black/white and `26h` the second
//!   ("red") RAM; a set black/white bit is white (§6.5, Table 6-5; the `24h`
//!   row).
//! * `11h` ID\[1:0\]: bit 0 X increments, bit 1 Y increments, `03h` at reset;
//!   `AM` (bit 2) picks which counter steps first (§8.2).
//! * `44h` counts X in bytes of eight sources, `45h` and `4Fh` take a 9-bit Y
//!   low byte first, and a window may be written end-first (§8.3–§8.5). The
//!   model's 8-bit X and 16-bit Y are a superset of every variant's range.
//! * `27h` answers a dummy byte first and reads the RAM `41h` bit 0 selects.
//! * `12h` leaves both RAMs alone ("RAM are unaffected by this command").
//! * `20h` raises `BUSY` for the length of the update; `2Fh` bit 2 is the
//!   busy flag.
//! * `22h` resets to `FFh`; `1Ah`/`1Bh` write and read the temperature
//!   register; `01h`, `0Ch`, `18h`, `21h`, `37h` (write register for display
//!   option), `3Ch` (border waveform) and `3Fh` (end option, `EOPT`) are the
//!   setup commands a driver writes.
//! * `47h` `66h`/`E6h` fill the whole black/white RAM on the SSD1683 and the
//!   SSD1681, whose step codes `110b` are the full panel height and width.
//! * `RES#` is active low and `BUSY` is high while the part works (Table 5-2).
//!
//! # Known differences from the data sheets
//!
//! Each of these is a place where a data sheet says something other than
//! what this model does on a path a driver already uses. The model's
//! behaviour is the confirmed one and is kept; these are recorded so the next
//! reader does not "fix" them from the document.
//!
//! * **`20h` latches whatever `22h` holds.** The data sheets run only the
//!   stages `22h` enables, and a sequence without the display stage (`80h`,
//!   `B1h`, `91h`, …) does not touch the glass. Here every activation
//!   latches the black/white RAM and counts an update.
//! * **`2Fh` reads `00h` when idle.** The data sheets give `01h` at reset:
//!   bits 1:0 are a chip ID of `01b`, and bits 5:4 report the `14h`/`15h`
//!   detections.
//! * **`2Dh` reads zeros.** The data sheets name it "OTP register read for
//!   display option" and answer eleven bytes: the `37h` VCOM OTP selection,
//!   the `2Ch` VCOM register, five display-mode bytes and four waveform
//!   version bytes.
//! * **The temperature register is one byte and starts at zero.** The SSD1683
//!   has an 8-bit register with a `7Fh` reset value; the SSD1680 and SSD1681
//!   have a 12-bit one written and read as two bytes (`A[11:4]`, then
//!   `A[3:0]` in the high nibble), resetting to `7Fh` and `7FFh`
//!   respectively. An update sequence with "load temperature value" also
//!   reloads it from the sensor on the real part.
//! * **`27h` steps the address counters.** The `27h` row of the command table
//!   says the pointers "advance accordingly", while §8.5 says the counter "is
//!   not automatically updated when data is read out from the RAM". The data
//!   sheet contradicts itself; the model follows the command table.
//! * **`01h` is storage.** Its `GD`, `SM` and `TB` bits choose the gate scan
//!   order on the real part (§8.1, Figure 8-1); here the board properties
//!   `mount` and `gate-order` stand in for them and the register changes
//!   nothing.
//! * **Nothing but `20h` is ever busy.** The data sheets also hold `BUSY` high
//!   through `12h`, the `46h`/`47h` fills, the detections and OTP commands,
//!   and keep it high for as long as `10h` deep sleep lasts. `10h` is
//!   unlisted here, so a driver that sends it finds the part still awake.
//! * **Commands are accepted while busy.** The data sheets say a command
//!   "should not be sent" while `BUSY` is high (Table 5-2); what the silicon
//!   does if one is was not established.
//!
//! No emulator and no driver's source was consulted (`ROADMAP.md` §1).
//!
//! # Framing
//!
//! 4-wire SPI: eight-bit words, most significant bit first, and a `D/C̅` pin.
//! A word clocked with `D/C̅` **low** is a command; the words that follow with
//! it **high** are that command's parameters, or its data, or — for a read
//! command — words the part answers on `miso`. A command is therefore
//! delimited by the pin rather than by a parameter count, as on the
//! [`st77xx`](crate::dev::sitronix::st77xx), and a long parameter list cannot
//! desynchronise the stream.
//!
//! # Display RAM
//!
//! Two RAMs of one bit a pixel, each `sources / 8` bytes a gate line: the
//! black-and-white one, and a second one a driver also fills and this model
//! only stores. The **X address counts bytes** (eight sources, the most
//! significant bit first) and the **Y address counts gate lines**. A write or
//! a read lands at the two address counters, which then step through the
//! window as the data entry mode says: X first, and Y when X leaves the
//! window. An address outside the RAM stores nothing and reads `FFh`.
//!
//! A **set bit is a white pixel.**
//!
//! # Commands
//!
//! | Op | Command | Here |
//! | --- | --- | --- |
//! | `12h` | software reset | the entry mode, both windows, both counters, the read selection and the update sequence return to their defaults; **both RAMs and the glass keep what they hold** |
//! | `11h` | data entry mode | bit 0: X counts up; bit 1: Y counts up. Clear, the counter runs down. Bit 2 (`AM`): Y steps first, and X when Y leaves the window. Default `03h` |
//! | `44h` | RAM X window: start, end (bytes) | modelled |
//! | `45h` | RAM Y window: start, end (gate lines, 16 bits each, low byte first) | modelled; a window written end-first is taken as the same span |
//! | `4Eh` / `4Fh` | RAM X / Y address counter | modelled |
//! | `24h` / `26h` | write the black-and-white RAM / the second RAM | modelled |
//! | `41h` | read RAM option | bit 0 selects the RAM `27h` reads |
//! | `27h` | read RAM | the first word answered is a dummy `00h`, then bytes at the counters, which step as for a write |
//! | `47h` / `46h` | fill the black-and-white / the second RAM with a regular pattern | the whole RAM, as a checkerboard: bit 7 is the first step's value, bits 6:4 the step height and bits 2:0 the step width, codes `000b`–`100b` being 8 to 128. `66h` fills it with black and `E6h` with white. Any other parameter is recorded as unlisted and fills nothing |
//! | `21h` | display update control 1 | storage, except that the low nibble of its first byte is the black-and-white RAM option an update reads through: `4h` bypasses the RAM as zeros (black), `8h` inverts it |
//! | `22h` | display update control 2: the update sequence | storage; `FFh` after a reset |
//! | `20h` | master activation: run the update | the black-and-white RAM, through `21h`'s option, is latched onto the glass, whatever sequence `22h` holds; `BUSY` goes high for `refresh-ticks` |
//! | `2Fh` | read status | bit 2 is `BUSY`; every other bit reads 0 |
//! | `1Ah` / `1Bh` | write / read the temperature register | one byte, read back as written. Nothing resets it |
//! | `2Dh` | read identification (the data sheets' OTP register read for display option) | zeros, for as many words as are clocked |
//! | `01h`, `0Ch`, `18h`, `3Ch` | driver output, soft start, temperature sensor, border waveform | storage: the first eight parameter bytes are kept, and cleared by a reset |
//! | `37h`, `3Fh` | write register for display option, end option (`EOPT`) | storage, on the same terms |
//! | `7Fh` | no operation | ends a RAM write or read; nothing else |
//!
//! Any other opcode is **recorded as unlisted and otherwise ignored**, its
//! parameters with it ([`Ssd16xx::unlisted_commands`]). That includes `10h`,
//! deep sleep: the sequences this model was written from never issue it, so
//! it is not interpreted, and a driver that sends it finds the part still
//! awake.
//!
//! # The update, `BUSY`, and time
//!
//! `20h` latches the frame **at once** and then holds `BUSY` high for
//! `refresh-ticks` ticks of the device's clock domain; while it is high,
//! status bit 2 reads set. How long a refresh takes is a property of the
//! panel and of the waveform it is driven with — a full refresh and a partial
//! one differ by an order of magnitude — and the data sheets give none (the
//! waveform's phase lengths are counted in frames of a programmable rate,
//! §6.6–§6.7), so it is a **property with no invented default**: at `0`,
//! the default, an update completes inside the byte that asked for it, `BUSY`
//! never rises, and the device needs no clock at all. A board that wants its
//! driver to see the wait gives the part a clock domain and a tick count.
//!
//! The wait is counted by the scheduler, a budget at a time
//! ([`Device::run`]), so it ends on a scheduler round's boundary rather than
//! on an exact tick. Commands sent while `BUSY` is high are **accepted**: a
//! second `20h` latches again and restarts the wait. What the silicon does
//! with a command it receives mid-refresh was not established.
//!
//! # Which way round the glass is
//!
//! How sources and gates land on the picture is a **board fact** no command
//! in the table can observe, so it is two properties:
//!
//! * `mount` — `normal`: sources run across the picture and gates down it, so
//!   a `sources × gates` picture. `transposed`: sources run **down** the
//!   picture and gates across it, a `gates × sources` picture, which is a
//!   landscape panel fitted upright.
//! * `gate-order` — `sequential`: gate line *n* is the *n*-th line of the
//!   picture. `interleaved`: the odd gate lines run forward over the first
//!   half of the picture and the even ones backward over the second half —
//!   line 1, 3, 5, … then …, 4, 2, 0 — which is how a panel whose gate
//!   drivers sit on both edges is bonded.
//!
//! # What a host is handed
//!
//! [`Panel::read_row`] gives the **glass**, not the RAM: `[255; 3]` for a
//! white pixel and `[0; 3]` for a black one, as intensities — `dev/` names no
//! colour. A panel that has never been updated is all zeros, which is black
//! here; what a real panel shows before its first refresh is whatever it was
//! last driven to.
//!
//! # Reset
//!
//! The `res` pin, active low: its falling edge does what `12h` does, drops
//! the command in progress and ends an update's wait, and every word clocked
//! while it is low is ignored and answered with an undriven `FFh`.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{
    BitOrder, ChipSelect, Format, MAX_CHIP_SELECTS, Mode, SlavePins, SpiSlave, buses as spi_buses,
    pin as spi_pin,
};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::dev::lcd::panel::{Built, Panel, PanelClass};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
const CLASS_NAME: &str = "solomon.ssd16xx";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The default panel: 400 sources.
pub const DEFAULT_SOURCES: u64 = 400;
/// The default panel: 300 gates.
pub const DEFAULT_GATES: u64 = 300;

/// The most sources this model addresses: the X address is one byte and
/// counts bytes of eight.
pub const MAX_SOURCES: u64 = 256 * 8;
/// The most gates this model holds. The Y address is sixteen bits; this is a
/// bound on the model's memory, not a fact about any part.
pub const MAX_GATES: u64 = 2048;

/// The data entry mode after a reset: both counters run up.
const RESET_ENTRY: u8 = 0x03;
/// Data entry mode: X counts up.
const ENTRY_X_UP: u8 = 1 << 0;
/// Data entry mode: Y counts up.
const ENTRY_Y_UP: u8 = 1 << 1;
/// Data entry mode, `AM`: the counters step in Y first, and X when Y leaves
/// the window (SSD1683 Rev 1.0 §8.2).
const ENTRY_Y_FIRST: u8 = 1 << 2;

/// The update sequence after a reset: every stage (`22h`, `A[7:0] = FFh
/// (POR)` in the SSD1680 Rev 1.4, SSD1681 Rev 0.13 and SSD1683 Rev 1.0
/// command tables). Stored only.
const RESET_SEQUENCE: u8 = 0xff;

/// Status (`2Fh`): an update is running.
pub const STATUS_BUSY: u8 = 1 << 2;

/// What an undriven, pulled-up `miso` reads as.
const UNDRIVEN: u8 = 0xff;

/// The opcodes, as far as the model interprets them.
pub mod op {
    /// Driver output control. Storage.
    pub const DRIVER_OUTPUT: u8 = 0x01;
    /// Soft start. Storage.
    pub const SOFT_START: u8 = 0x0c;
    /// Data entry mode.
    pub const DATA_ENTRY: u8 = 0x11;
    /// Software reset.
    pub const SW_RESET: u8 = 0x12;
    /// Temperature sensor selection. Storage.
    pub const TEMP_SENSOR: u8 = 0x18;
    /// Write the temperature register.
    pub const TEMP_WRITE: u8 = 0x1a;
    /// Read the temperature register.
    pub const TEMP_READ: u8 = 0x1b;
    /// Master activation: run the update.
    pub const ACTIVATE: u8 = 0x20;
    /// Display update control. Storage.
    pub const UPDATE_CONTROL: u8 = 0x21;
    /// The update sequence the next activation runs. Storage.
    pub const UPDATE_SEQUENCE: u8 = 0x22;
    /// Write the black-and-white RAM.
    pub const WRITE_RAM: u8 = 0x24;
    /// Write the second RAM.
    pub const WRITE_RAM2: u8 = 0x26;
    /// Read the RAM `READ_OPTION` selected.
    pub const READ_RAM: u8 = 0x27;
    /// Read identification. Zeros. The data sheets name `2Dh` "OTP register
    /// read for display option" and answer eleven bytes of OTP and register
    /// content; see the module docs' known differences.
    pub const READ_ID: u8 = 0x2d;
    /// Read status.
    pub const STATUS: u8 = 0x2f;
    /// Write register for display option (the data sheets' name). Storage.
    pub const SETUP_37: u8 = 0x37;
    /// Border waveform. Storage.
    pub const BORDER: u8 = 0x3c;
    /// End option, `EOPT` (the data sheets' name). Storage.
    pub const SETUP_3F: u8 = 0x3f;
    /// Read RAM option: bit 0 selects the RAM.
    pub const READ_OPTION: u8 = 0x41;
    /// RAM X window.
    pub const X_WINDOW: u8 = 0x44;
    /// RAM Y window.
    pub const Y_WINDOW: u8 = 0x45;
    /// Fill the second RAM with a regular pattern.
    pub const FILL2: u8 = 0x46;
    /// Fill the black-and-white RAM with a regular pattern.
    pub const FILL: u8 = 0x47;
    /// RAM X address counter.
    pub const X_COUNTER: u8 = 0x4e;
    /// RAM Y address counter.
    pub const Y_COUNTER: u8 = 0x4f;
    /// No operation: ends a RAM write or read and does nothing else.
    pub const NOP: u8 = 0x7f;
}

/// The setup commands that are storage, in the order [`Registers::setup`]
/// keeps them.
pub const SETUP_OPS: [u8; 7] = [
    op::DRIVER_OUTPUT,
    op::SOFT_START,
    op::TEMP_SENSOR,
    op::UPDATE_CONTROL,
    op::SETUP_37,
    op::BORDER,
    op::SETUP_3F,
];

/// The `47h` parameter, less its value bit, that fills the whole RAM.
const FILL_WHOLE: u8 = 0x66;
/// The `47h` parameter's value bit.
const FILL_VALUE: u8 = 0x80;
/// The largest step code (`100b`, 128) whose size every variant shares; the
/// codes above it name a size that differs between the SSD1680, SSD1681 and
/// SSD1683 (the "Auto Write ... RAM for Regular Pattern" rows of each command
/// table).
const FILL_STEP_MAX: u8 = 4;

/// `21h`, first parameter, low nibble: the black-and-white RAM option.
const BW_OPTION_MASK: u8 = 0x0f;
/// The black-and-white RAM option: the update reads the RAM as all zeros.
const BW_OPTION_BYPASS: u8 = 0x04;
/// The black-and-white RAM option: the update reads the RAM inverted.
const BW_OPTION_INVERT: u8 = 0x08;

// ---------------------------------------------------------------------------
// Board facts
// ---------------------------------------------------------------------------

/// Which way the sources run across the picture.
///
/// A board fact, not a register: see the module docs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mount {
    /// Sources across the picture, gates down it.
    #[default]
    Normal,
    /// Sources down the picture, gates across it.
    Transposed,
}

impl Mount {
    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["normal", "transposed"];

    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Mount> {
        match name {
            "normal" => Some(Mount::Normal),
            "transposed" => Some(Mount::Transposed),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Mount::Normal => "normal",
            Mount::Transposed => "transposed",
        }
    }
}

/// Which gate line drives which line of the picture.
///
/// A board fact, not a register: see the module docs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GateOrder {
    /// Gate line *n* is the *n*-th line.
    #[default]
    Sequential,
    /// The odd gate lines forward over the first half, the even ones backward
    /// over the second.
    Interleaved,
}

impl GateOrder {
    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["sequential", "interleaved"];

    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<GateOrder> {
        match name {
            "sequential" => Some(GateOrder::Sequential),
            "interleaved" => Some(GateOrder::Interleaved),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            GateOrder::Sequential => "sequential",
            GateOrder::Interleaved => "interleaved",
        }
    }

    /// The gate line behind position `at` of `gates` along the gate axis.
    #[must_use]
    pub const fn gate(self, at: u32, gates: u32) -> u32 {
        match self {
            GateOrder::Sequential => at,
            GateOrder::Interleaved => {
                if at < gates / 2 {
                    2 * at + 1
                } else {
                    2 * (gates - 1 - at)
                }
            }
        }
    }
}

/// The pin names a machine description wires, beyond the bus's own.
pub mod pin {
    /// The data/command select, `D/C̅`. High is data.
    pub const DC: &str = "dc";
    /// The reset input, active low.
    pub const RES: &str = "res";
    /// The busy output, high while an update runs.
    pub const BUSY: &str = "busy";

    /// Wire line for [`DC`]. Numbered past the SPI front end's lines.
    pub const DC_LINE: u32 = 16;
    /// Wire line for [`RES`].
    pub const RES_LINE: u32 = 17;
}

// ---------------------------------------------------------------------------
// Registers
// ---------------------------------------------------------------------------

/// The parameters of one setup command the model only stores.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct Kept {
    /// The first eight parameter bytes of the last time it was sent.
    pub bytes: [u8; 8],
    /// How many of them were sent, at most eight.
    pub len: u8,
}

/// Everything a reset returns to its default.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Registers {
    /// `11h`: the data entry mode.
    pub entry: u8,
    /// `44h`: the first and last X address (bytes) of the window.
    pub x_window: (u8, u8),
    /// `45h`: the first and last Y address (gate lines) of the window, as
    /// written.
    pub y_window: (u16, u16),
    /// `4Eh`: the X address counter.
    pub x: u8,
    /// `4Fh`: the Y address counter.
    pub y: u16,
    /// `41h`: the read RAM option. Bit 0 selects the RAM `27h` reads.
    pub read_option: u8,
    /// `22h`: the update sequence. Stored; every activation latches the
    /// black-and-white RAM whatever it holds.
    pub update_sequence: u8,
    /// The setup commands, in [`SETUP_OPS`] order. Stored; inert.
    pub setup: [Kept; SETUP_OPS.len()],
}

impl Registers {
    /// The defaults for a RAM of `line` bytes by `gates` lines: both counters
    /// up, the windows the whole RAM, the counters at its origin.
    #[must_use]
    pub fn new(line: u32, gates: u32) -> Registers {
        Registers {
            entry: RESET_ENTRY,
            x_window: (0, (line - 1) as u8),
            y_window: (0, (gates - 1) as u16),
            x: 0,
            y: 0,
            read_option: 0,
            update_sequence: RESET_SEQUENCE,
            setup: [Kept::default(); SETUP_OPS.len()],
        }
    }

    /// What a driver last sent with setup command `opcode`, if it is one of
    /// [`SETUP_OPS`].
    #[must_use]
    pub fn kept(&self, opcode: u8) -> Option<&[u8]> {
        let at = SETUP_OPS.iter().position(|known| *known == opcode)?;
        let kept = &self.setup[at];
        Some(&kept.bytes[..usize::from(kept.len)])
    }

    /// Step the address counters through the window, as the entry mode says:
    /// X first and Y when X leaves the window, or with `AM` set the other way
    /// round.
    fn advance(&mut self) {
        let (x0, x1) = self.x_window;
        let (y0, y1) = (
            self.y_window.0.min(self.y_window.1),
            self.y_window.0.max(self.y_window.1),
        );
        let x_up = self.entry & ENTRY_X_UP != 0;
        let y_up = self.entry & ENTRY_Y_UP != 0;
        if self.entry & ENTRY_Y_FIRST != 0 {
            if step(&mut self.y, y0, y1, y_up) {
                step(&mut self.x, x0, x1, x_up);
            }
        } else if step(&mut self.x, x0, x1, x_up) {
            step(&mut self.y, y0, y1, y_up);
        }
    }
}

/// Step one address counter through `first..=last`, up or down, and say
/// whether it left the window and came back in at the other end.
fn step<T>(at: &mut T, first: T, last: T, up: bool) -> bool
where
    T: Copy + PartialOrd + core::ops::Add<Output = T> + core::ops::Sub<Output = T> + From<u8>,
{
    if up {
        if *at >= last {
            *at = first;
            return true;
        }
        *at = *at + T::from(1);
    } else {
        if *at <= first {
            *at = last;
            return true;
        }
        *at = *at - T::from(1);
    }
    false
}

/// What a regular-pattern fill (`46h`, `47h`) paints over a RAM of `line`
/// bytes by `gates` lines, or `None` for a parameter this model does not
/// interpret.
///
/// `A[7]` is the first step's value, `A[6:4]` the step height in gate lines
/// and `A[2:0]` the step width in sources: `000b` to `100b` are 8, 16, 32, 64
/// and 128 on every variant. The value alternates at every step in both
/// directions, a checkerboard whose top-left cell holds `A[7]`. Of the larger,
/// variant-specific codes only `66h` is interpreted, as the whole RAM in one
/// step (SSD1683 Rev 1.0 and SSD1681 Rev 0.13: height `110b` and width
/// `110b` are the full panel).
fn pattern(param: u8, line: u32, gates: u32) -> Option<Vec<u8>> {
    let bytes = line as usize * gates as usize;
    let first = if param & FILL_VALUE != 0 { 0xff } else { 0x00 };
    if param & !FILL_VALUE == FILL_WHOLE {
        return Some(alloc::vec![first; bytes]);
    }
    let (height, width) = ((param >> 4) & 7, param & 7);
    if param & 0x08 != 0 || height > FILL_STEP_MAX || width > FILL_STEP_MAX {
        return None;
    }
    // Both steps are a whole number of bytes wide, so a byte is one value.
    let (height, width_bytes) = (8u32 << height, 1u32 << width);
    let mut ram = Vec::with_capacity(bytes);
    for gate in 0..gates {
        for x in 0..line {
            let odd = (gate / height + x / width_bytes) & 1 != 0;
            ram.push(if odd { !first } else { first });
        }
    }
    Some(ram)
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An SSD16xx-class e-paper controller as a device.
#[derive(Debug)]
pub struct Ssd16xx {
    shared: Arc<Shared>,
    /// The SPI bit-level front end, for a board that wires the pins.
    pins: Arc<SlavePins>,
    /// The `dc` and `res` pins handed out by [`Device::sink`], kept alive
    /// because a net refers to its sinks weakly (`core::device`).
    control: Mutex<Vec<Arc<ControlSink>>>,
}

/// Everything both halves of the device reach.
struct Shared {
    core: Mutex<Core>,
    /// The `busy` output, once a board has wired it.
    busy: Mutex<Option<WireSource>>,
    /// Sources: pixels along the X address.
    sources: u32,
    /// Gates: lines along the Y address.
    gates: u32,
    /// Bytes of one gate line.
    line: u32,
    mount: Mount,
    gate_order: GateOrder,
    /// Device-clock ticks an update holds `BUSY` for.
    refresh_ticks: u64,
}

/// The saved state and the two input pins, under one lock.
#[derive(Debug)]
struct Core {
    state: State,
    /// The `D/C̅` pin. High is data.
    dc: Level,
    /// The reset pin. Low resets.
    ///
    /// It starts **high**, not at the low level a fresh net idles at: a board
    /// that leaves the pin to its power-on circuit must not hold this part in
    /// reset merely because the machine file did not name it.
    res: Level,
}

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// The black-and-white RAM and the second RAM, `line × gates` bytes each.
    ram: [Vec<u8>; 2],
    /// What the glass shows: the black-and-white RAM as of the last update.
    shown: Vec<u8>,
    /// How many updates have run.
    generation: u64,
    regs: Registers,
    /// `1Ah`: the temperature register. Outside [`Registers`] because no
    /// reset touches it.
    temperature: u8,
    /// The command in progress.
    cmd: Option<u8>,
    /// Data words seen since the command, saturating.
    seen: u32,
    /// The first parameter bytes of the command in progress.
    args: [u8; 4],
    /// Device-clock ticks `BUSY` stays high for; 0 when idle.
    busy_left: u64,
    /// One bit per opcode the model was sent and does not know.
    unlisted: [u8; 32],
}

impl State {
    fn new(line: u32, gates: u32) -> State {
        let bytes = line as usize * gates as usize;
        State {
            ram: [alloc::vec![0; bytes], alloc::vec![0; bytes]],
            shown: alloc::vec![0; bytes],
            generation: 0,
            regs: Registers::new(line, gates),
            temperature: 0,
            cmd: None,
            seen: 0,
            args: [0; 4],
            busy_left: 0,
            unlisted: [0; 32],
        }
    }

    fn note_unlisted(&mut self, opcode: u8) {
        self.unlisted[usize::from(opcode >> 3)] |= 1 << (opcode & 7);
    }
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("sources", &self.sources)
            .field("gates", &self.gates)
            .field("mount", &self.mount)
            .field("gate_order", &self.gate_order)
            .field("refresh_ticks", &self.refresh_ticks);
        match self.core.try_lock() {
            // The RAMs are the bulk of the state and never what the reader of
            // a failing test wants first.
            Some(core) => s.field("regs", &core.state.regs).finish(),
            None => s.field("regs", &"<in use>").finish(),
        }
    }
}

impl Ssd16xx {
    /// Validate `props` and build the controller.
    ///
    /// Properties:
    ///
    /// * `sources`, `gates` — the panel. 400 × 300 by default; `sources` is a
    ///   whole number of bytes.
    /// * `mount` — `normal` (the default) or `transposed`.
    /// * `gate-order` — `sequential` (the default) or `interleaved`.
    /// * `refresh-ticks` — device-clock ticks an update holds `BUSY` high
    ///   for. 0 by default: never busy, and no clock domain needed.
    /// * `bus`, `cs` — the named SPI bus and chip select.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or out-of-range property;
    /// [`Error::Config`] for an unknown mount or gate order, or a `sources`
    /// that is not a whole number of bytes.
    pub fn new(props: &Props) -> Result<Ssd16xx> {
        let mut r = props.reader();
        let sources = r.or_range("sources", DEFAULT_SOURCES, 8..=MAX_SOURCES)?;
        let gates = r.or_range("gates", DEFAULT_GATES, 1..=MAX_GATES)?;
        let mount_name = r.or("mount", String::from("normal"))?;
        let order_name = r.or("gate-order", String::from("sequential"))?;
        let refresh_ticks: u64 = r.or("refresh-ticks", 0)?;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs = r.or_range("cs", 0u64, 0..=MAX_CHIP_SELECTS as u64 - 1)?;
        r.finish()?;

        let bad = |message: String| Error::Config {
            at: String::from(CLASS_NAME),
            message,
        };
        if !sources.is_multiple_of(8) {
            return Err(bad(alloc::format!(
                "`sources` is {sources}; the X address counts bytes of eight sources, so a panel \
                 is a whole number of them"
            )));
        }
        let mount = Mount::from_name(&mount_name).ok_or_else(|| {
            bad(alloc::format!(
                "`mount` is `{mount_name}`; the sources run one of {:?} ways, which is a board \
                 fact rather than a register",
                Mount::NAMES
            ))
        })?;
        let gate_order = GateOrder::from_name(&order_name).ok_or_else(|| {
            bad(alloc::format!(
                "`gate-order` is `{order_name}`; a panel's gates are bonded one of {:?} ways",
                GateOrder::NAMES
            ))
        })?;

        let line = (sources / 8) as u32;
        let shared = Arc::new(Shared {
            core: Mutex::with_rank(
                LockRank::DEVICE,
                Core {
                    state: State::new(line, gates as u32),
                    dc: Level::Low,
                    res: Level::High,
                },
            ),
            busy: Mutex::with_rank(LockRank::LEAF, None),
            sources: sources as u32,
            gates: gates as u32,
            line,
            mount,
            gate_order,
            refresh_ticks,
        });
        let pins = Arc::new(SlavePins::new(Arc::clone(&shared) as Arc<dyn SpiSlave>));

        // Opening a bus is allocation into this build's own host-object table
        // and nothing outside the machine can see it; the bus wants its slaves
        // at construction, as it does the `ssd1306`'s.
        if let Some(name) = bus_name {
            let bus = spi_buses::attach(props, &name)?;
            bus.attach(
                ChipSelect(cs as u8),
                Arc::clone(&shared) as Arc<dyn SpiSlave>,
            )?;
        }

        Ok(Ssd16xx {
            shared,
            pins,
            control: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        })
    }

    /// The panel as the controller addresses it: `(sources, gates)`.
    #[must_use]
    pub fn panel_size(&self) -> (u32, u32) {
        (self.shared.sources, self.shared.gates)
    }

    /// The registers a reset restores, as they stand.
    #[must_use]
    pub fn registers(&self) -> Registers {
        self.shared.core.lock().state.regs
    }

    /// The temperature register.
    #[must_use]
    pub fn temperature(&self) -> u8 {
        self.shared.core.lock().state.temperature
    }

    /// Every byte of one RAM, gate line 0 first: `0` is the black-and-white
    /// RAM, `1` the second.
    #[must_use]
    pub fn ram(&self, which: usize) -> Vec<u8> {
        self.shared.core.lock().state.ram[which & 1].clone()
    }

    /// What the glass holds, in RAM layout: the black-and-white RAM as of the
    /// last update.
    #[must_use]
    pub fn glass(&self) -> Vec<u8> {
        self.shared.core.lock().state.shown.clone()
    }

    /// How many updates have run.
    #[must_use]
    pub fn updates(&self) -> u64 {
        self.shared.core.lock().state.generation
    }

    /// Whether an update is running: the level of `BUSY`.
    #[must_use]
    pub fn busy(&self) -> bool {
        self.shared.core.lock().state.busy_left != 0
    }

    /// Every opcode the model was sent and does not know, in order.
    #[must_use]
    pub fn unlisted_commands(&self) -> Vec<u8> {
        let core = self.shared.core.lock();
        (0..=u8::MAX)
            .filter(|code| core.state.unlisted[usize::from(code >> 3)] & (1 << (code & 7)) != 0)
            .collect()
    }

    /// This part as an SPI slave, for a test or an embedder that owns its own
    /// bus.
    #[must_use]
    pub fn spi_slave(&self) -> Arc<dyn SpiSlave> {
        Arc::clone(&self.shared) as Arc<dyn SpiSlave>
    }

    /// This part as a picture.
    #[must_use]
    pub fn panel(&self) -> Arc<dyn Panel> {
        Arc::clone(&self.shared) as Arc<dyn Panel>
    }

    /// The panel's SPI pins, for a controller that drives them directly.
    #[must_use]
    pub fn pins(&self) -> &Arc<SlavePins> {
        &self.pins
    }

    /// Drive the `D/C̅` pin without a wire.
    pub fn set_dc(&self, level: Level) {
        self.shared.core.lock().dc = level;
    }

    /// Feed one word in, as the transport would, and return what the part
    /// answers. `data` is what the `D/C̅` pin said.
    pub fn feed(&self, data: bool, byte: u8) -> u8 {
        self.shared.feed(data, byte)
    }

    /// Let `ticks` of the device clock pass, ending an update that is due.
    pub fn advance(&self, ticks: u64) {
        let ended = {
            let mut core = self.shared.core.lock();
            let left = core.state.busy_left;
            core.state.busy_left = left.saturating_sub(ticks);
            left != 0 && core.state.busy_left == 0
        };
        if ended {
            self.shared.drive_busy();
        }
    }
}

// ---------------------------------------------------------------------------
// The command set
// ---------------------------------------------------------------------------

impl Shared {
    /// One word from the transport.
    fn feed(&self, data: bool, byte: u8) -> u8 {
        let (out, moved) = {
            let mut core = self.core.lock();
            if core.res.is_low() {
                return UNDRIVEN;
            }
            let was = core.state.busy_left != 0;
            let out = if data {
                self.data(&mut core.state, byte)
            } else {
                self.command(&mut core.state, byte);
                UNDRIVEN
            };
            (out, was != (core.state.busy_left != 0))
        };
        // Outside the lock: the pin reaches another device.
        if moved {
            self.drive_busy();
        }
        out
    }

    /// Put `busy` where the state says. Never called with the state held.
    fn drive_busy(&self) {
        let busy = self.core.lock().state.busy_left != 0;
        // Bind first: the guard must be gone before the wire reaches its sink.
        let out = self.busy.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(busy));
        }
    }

    /// Where the address counters point, if that is inside the RAM.
    fn at(&self, regs: &Registers) -> Option<usize> {
        let (x, y) = (u32::from(regs.x), u32::from(regs.y));
        (x < self.line && y < self.gates).then(|| (y * self.line + x) as usize)
    }

    /// A word with `D/C̅` low: a command starts.
    fn command(&self, state: &mut State, opcode: u8) {
        state.cmd = Some(opcode);
        state.seen = 0;
        state.args = [0; 4];
        match opcode {
            op::SW_RESET => state.regs = Registers::new(self.line, self.gates),
            op::ACTIVATE => {
                // `21h`'s black-and-white RAM option says what the update
                // reads; the red-RAM nibble and the second byte do not reach
                // a black-and-white glass.
                let option = state
                    .regs
                    .kept(op::UPDATE_CONTROL)
                    .and_then(|kept| kept.first().copied())
                    .unwrap_or(0)
                    & BW_OPTION_MASK;
                let State { ram, shown, .. } = state;
                match option {
                    BW_OPTION_BYPASS => shown.fill(0),
                    BW_OPTION_INVERT => {
                        for (glass, byte) in shown.iter_mut().zip(&ram[0]) {
                            *glass = !*byte;
                        }
                    }
                    _ => shown.copy_from_slice(&ram[0]),
                }
                state.generation = state.generation.wrapping_add(1);
                state.busy_left = self.refresh_ticks;
            }
            op::DATA_ENTRY
            | op::TEMP_WRITE
            | op::TEMP_READ
            | op::UPDATE_SEQUENCE
            | op::WRITE_RAM
            | op::WRITE_RAM2
            | op::READ_RAM
            | op::READ_ID
            | op::STATUS
            | op::READ_OPTION
            | op::X_WINDOW
            | op::Y_WINDOW
            | op::FILL
            | op::FILL2
            | op::X_COUNTER
            | op::Y_COUNTER
            | op::NOP => {}
            _ => {
                if let Some(at) = SETUP_OPS.iter().position(|known| *known == opcode) {
                    // Sent again, its parameters start again.
                    state.regs.setup[at] = Kept::default();
                } else {
                    state.note_unlisted(opcode);
                }
            }
        }
    }

    /// What the part answers to the next word of the command in progress, if
    /// that command is a read. No side effects.
    fn answer(&self, state: &State) -> Option<u8> {
        match state.cmd? {
            // The first word clocked out is a dummy.
            op::READ_RAM if state.seen == 0 => Some(0x00),
            op::READ_RAM => {
                let which = usize::from(state.regs.read_option & 1);
                Some(
                    self.at(&state.regs)
                        .map_or(UNDRIVEN, |at| state.ram[which][at]),
                )
            }
            op::STATUS => Some(if state.busy_left != 0 { STATUS_BUSY } else { 0 }),
            op::TEMP_READ => Some(state.temperature),
            op::READ_ID => Some(0x00),
            _ => None,
        }
    }

    /// A word with `D/C̅` high, for the command in progress; the return value
    /// is what the part drives back.
    fn data(&self, state: &mut State, byte: u8) -> u8 {
        let Some(opcode) = state.cmd else {
            return UNDRIVEN;
        };
        let index = state.seen;
        let answer = self.answer(state);
        state.seen = state.seen.saturating_add(1);

        if let Some(out) = answer {
            if opcode == op::READ_RAM && index != 0 {
                state.regs.advance();
            }
            return out;
        }
        match opcode {
            op::WRITE_RAM | op::WRITE_RAM2 => {
                if let Some(at) = self.at(&state.regs) {
                    state.ram[usize::from(opcode == op::WRITE_RAM2)][at] = byte;
                }
                state.regs.advance();
            }
            _ => {
                if let Some(slot) = state.args.get_mut(index as usize) {
                    *slot = byte;
                }
                self.parameter(state, opcode, index, byte);
            }
        }
        UNDRIVEN
    }

    /// Parameter `index` of `opcode` has arrived; `state.args` holds the
    /// first four.
    fn parameter(&self, state: &mut State, opcode: u8, index: u32, byte: u8) {
        let args = state.args;
        match (opcode, index) {
            (op::DATA_ENTRY, 0) => state.regs.entry = byte,
            (op::TEMP_WRITE, 0) => state.temperature = byte,
            (op::UPDATE_SEQUENCE, 0) => state.regs.update_sequence = byte,
            (op::READ_OPTION, 0) => state.regs.read_option = byte,
            (op::X_WINDOW, 1) => state.regs.x_window = (args[0], args[1]),
            (op::Y_WINDOW, 3) => {
                state.regs.y_window = (
                    u16::from_le_bytes([args[0], args[1]]),
                    u16::from_le_bytes([args[2], args[3]]),
                );
            }
            (op::X_COUNTER, 0) => state.regs.x = byte,
            (op::Y_COUNTER, 1) => state.regs.y = u16::from_le_bytes([args[0], args[1]]),
            (op::FILL | op::FILL2, 0) => match pattern(byte, self.line, self.gates) {
                Some(fill) => state.ram[usize::from(opcode == op::FILL2)] = fill,
                None => state.note_unlisted(opcode),
            },
            _ => {
                if let Some(at) = SETUP_OPS.iter().position(|known| *known == opcode) {
                    let kept = &mut state.regs.setup[at];
                    if let Some(slot) = kept.bytes.get_mut(index as usize) {
                        *slot = byte;
                        kept.len = index as u8 + 1;
                    }
                }
            }
        }
    }

    /// What the reset pin does: `12h`, and the command and the update in
    /// progress are dropped. Both RAMs and the glass survive.
    fn hardware_reset(&self, state: &mut State) {
        state.regs = Registers::new(self.line, self.gates);
        state.cmd = None;
        state.seen = 0;
        state.args = [0; 4];
        state.busy_left = 0;
    }
}

// ---------------------------------------------------------------------------
// The picture
// ---------------------------------------------------------------------------

impl Panel for Shared {
    fn geometry(&self) -> (u32, u32) {
        match self.mount {
            Mount::Normal => (self.sources, self.gates),
            Mount::Transposed => (self.gates, self.sources),
        }
    }

    fn generation(&self) -> u64 {
        self.core.lock().state.generation
    }

    fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        let (width, height) = self.geometry();
        if y >= height {
            return;
        }
        let core = self.core.lock();
        let shown = &core.state.shown;
        let line = self.line as usize;
        let width = (width as usize).min(dst.len());
        // The glass, not the RAM: a set bit is a white pixel.
        let pixel = |gate: u32, source: u32| -> [u8; 3] {
            let byte = shown[gate as usize * line + (source / 8) as usize];
            if byte & (0x80 >> (source % 8)) != 0 {
                [255; 3]
            } else {
                [0; 3]
            }
        };
        match self.mount {
            Mount::Normal => {
                let gate = self.gate_order.gate(y, self.gates);
                for (x, out) in dst[..width].iter_mut().enumerate() {
                    *out = pixel(gate, x as u32);
                }
            }
            Mount::Transposed => {
                for (x, out) in dst[..width].iter_mut().enumerate() {
                    *out = pixel(self.gate_order.gate(x as u32, self.gates), y);
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// The SPI face
// ---------------------------------------------------------------------------

impl SpiSlave for Shared {
    fn format(&self) -> Format {
        Format::new(Mode::Mode0, 8, BitOrder::MsbFirst)
    }

    fn select(&self, _selected: bool) {
        // Nothing commits on the chip select: each word is acted on as it
        // completes, and a command is delimited by `D/C̅`.
    }

    fn transfer(&self, mosi: u32) -> u32 {
        // The pin says which it is, sampled with the word. Read into a local
        // and released before `feed`, which takes the same lock.
        let data = self.core.lock().dc.is_high();
        u32::from(self.feed(data, (mosi & 0xff) as u8))
    }

    fn peek(&self) -> u32 {
        // What a *data* word would be answered with, whatever `D/C̅` says now:
        // a wired master raises the pin after the command word has been
        // clocked, which is after the shift register was loaded for the next
        // one, and the first word of a read must already be in it.
        let core = self.core.lock();
        if core.res.is_low() {
            return u32::from(UNDRIVEN);
        }
        u32::from(self.answer(&core.state).unwrap_or(UNDRIVEN))
    }
}

// ---------------------------------------------------------------------------
// The control pins
// ---------------------------------------------------------------------------

/// One of the panel's two control inputs.
struct ControlSink {
    shared: Arc<Shared>,
    line: u32,
}

impl fmt::Debug for ControlSink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ControlSink")
            .field("line", &self.line)
            .finish()
    }
}

impl WireSink for ControlSink {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        let moved = {
            let mut core = self.shared.core.lock();
            match self.line {
                pin::DC_LINE => {
                    core.dc = level;
                    false
                }
                pin::RES_LINE => {
                    let was = core.res;
                    core.res = level;
                    // Modelled on the falling edge, which is when a board's
                    // power-on circuit and a driver's pulse both do it; the
                    // part ignores the bus for as long as the pin stays low.
                    if was.is_high() && level.is_low() {
                        let busy = core.state.busy_left != 0;
                        self.shared.hardware_reset(&mut core.state);
                        busy
                    } else {
                        false
                    }
                }
                _ => false,
            }
        };
        if moved {
            self.shared.drive_busy();
        }
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Ssd16xx {
    fn class(&self) -> &'static DeviceClass {
        &SSD16XX_CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward is left to do: the SPI bus takes its slaves at
        // construction, for the reason `new` gives.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut core = self.shared.core.lock();
            // Both RAMs and the glass survive a board reset, as they do the
            // pin: an e-paper panel keeps its picture without power, and that
            // is the point of one.
            self.shared.hardware_reset(&mut core.state);
        }
        self.pins.reset();
        self.shared.drive_busy();
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            pin::BUSY => {
                *self.shared.busy.lock() = Some(source);
                Ok(())
            }
            spi_pin::MISO_NAME => {
                self.pins.connect_miso(source);
                Ok(())
            }
            _ => Err(Error::Config {
                at: String::from(port),
                message: alloc::format!(
                    "an SSD16xx drives `{}` and `{}` and nothing else",
                    pin::BUSY,
                    spi_pin::MISO_NAME
                ),
            }),
        }
    }

    fn announce(&self, port: &str) {
        match port {
            pin::BUSY => self.shared.drive_busy(),
            spi_pin::MISO_NAME => self.pins.publish_miso(),
            _ => {}
        }
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let control = |line: u32| -> SinkPin {
            let pin = Arc::new(ControlSink {
                shared: Arc::clone(&self.shared),
                line,
            });
            // Kept, because a net refers to its sinks weakly.
            self.control.lock().push(Arc::clone(&pin));
            SinkPin {
                sink: pin as Arc<dyn WireSink>,
                line,
            }
        };
        let spi = |line: u32| SinkPin {
            sink: self.pins.sink(line),
            line,
        };
        match port {
            pin::DC => Some(control(pin::DC_LINE)),
            pin::RES => Some(control(pin::RES_LINE)),
            spi_pin::SCK_NAME => Some(spi(spi_pin::SCK)),
            spi_pin::MOSI_NAME => Some(spi(spi_pin::MOSI)),
            spi_pin::CS_NAME => Some(spi(spi_pin::CS)),
            _ => None,
        }
    }

    fn is_runnable(&self) -> bool {
        // Only to count an update's wait: a panel whose updates take no time
        // has no use for a clock domain and does not ask for one.
        self.shared.refresh_ticks != 0
    }

    fn run(&self, budget: Budget) -> Consumed {
        self.advance(budget.ticks);
        Consumed::new(budget.ticks)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let core = self.shared.core.lock();
        let state = &core.state;
        // **Both pictures are architectural state**: the RAM the guest is
        // filling and the frame the glass holds have no RAM device to be
        // saved with (`crate::dev::lcd::panel`).
        w.write_bytes(&state.ram[0])?;
        w.write_bytes(&state.ram[1])?;
        w.write_bytes(&state.shown)?;
        w.write_u64(state.generation)?;
        let r = &state.regs;
        w.write_u8(r.entry)?;
        w.write_u8(r.x_window.0)?;
        w.write_u8(r.x_window.1)?;
        w.write_u16(r.y_window.0)?;
        w.write_u16(r.y_window.1)?;
        w.write_u8(r.x)?;
        w.write_u16(r.y)?;
        w.write_u8(r.read_option)?;
        w.write_u8(r.update_sequence)?;
        for kept in &r.setup {
            w.write_all(&kept.bytes)?;
            w.write_u8(kept.len)?;
        }
        w.write_u8(state.temperature)?;
        // The command in progress, so a snapshot taken inside a RAM write
        // resumes it rather than dropping the rest of the frame.
        w.write_bool(state.cmd.is_some())?;
        w.write_u8(state.cmd.unwrap_or(0))?;
        w.write_u32(state.seen)?;
        w.write_all(&state.args)?;
        w.write_u64(state.busy_left)?;
        w.write_all(&state.unlisted)?;
        drop(core);
        let (rx, tx, count, selected, sck, mosi, loaded) = self.pins.snapshot();
        w.write_u32(rx)?;
        w.write_u32(tx)?;
        w.write_u8(count)?;
        w.write_bool(selected)?;
        w.write_bool(sck)?;
        w.write_bool(mosi)?;
        w.write_bool(loaded)
        // `dc` and `res` are not saved: they are levels *other* devices
        // drive, and each restores its own state and drives them again
        // (`ROADMAP.md` §4.5).
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::new(self.shared.line, self.shared.gates);
        let bytes = state.shown.len();
        let picture = |r: &mut ChunkReader<'_>| -> Result<Vec<u8>> {
            let data = r.read_bytes()?;
            if data.len() != bytes {
                return Err(Error::State(alloc::format!(
                    "an SSD16xx snapshot of a {}-byte RAM, for a panel of {bytes}",
                    data.len()
                )));
            }
            Ok(data.to_vec())
        };
        state.ram[0] = picture(r)?;
        state.ram[1] = picture(r)?;
        state.shown = picture(r)?;
        state.generation = r.read_u64()?;
        let regs = &mut state.regs;
        regs.entry = r.read_u8()?;
        regs.x_window = (r.read_u8()?, r.read_u8()?);
        regs.y_window = (r.read_u16()?, r.read_u16()?);
        regs.x = r.read_u8()?;
        regs.y = r.read_u16()?;
        regs.read_option = r.read_u8()?;
        regs.update_sequence = r.read_u8()?;
        for kept in &mut regs.setup {
            for slot in &mut kept.bytes {
                *slot = r.read_u8()?;
            }
            // A snapshot is untrusted input: the length indexes the bytes.
            kept.len = r.read_u8()?.min(kept.bytes.len() as u8);
        }
        state.temperature = r.read_u8()?;
        // Both fields are always written, so both are always read.
        let has_cmd = r.read_bool()?;
        let cmd = r.read_u8()?;
        state.cmd = has_cmd.then_some(cmd);
        state.seen = r.read_u32()?;
        for slot in &mut state.args {
            *slot = r.read_u8()?;
        }
        state.busy_left = r.read_u64()?;
        for slot in &mut state.unlisted {
            *slot = r.read_u8()?;
        }
        let pins = (
            r.read_u32()?,
            r.read_u32()?,
            r.read_u8()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
        );

        self.shared.core.lock().state = state;
        self.pins.restore(pins);
        self.shared.drive_busy();
        Ok(())
    }
}

impl Instance for Ssd16xx {}

/// The `solomon.ssd16xx` device class.
pub static SSD16XX_CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Solomon Systech SSD16xx-class black-and-white e-paper controller: windowed RAM over \
              SPI, an update that latches the glass, and a BUSY pin",
    properties: &[
        PropertySpec {
            name: "sources",
            kind: ValueKind::Uint,
            required: false,
            summary: "pixels along the X address, a whole number of bytes (default 400)",
        },
        PropertySpec {
            name: "gates",
            kind: ValueKind::Uint,
            required: false,
            summary: "lines along the Y address (default 300)",
        },
        PropertySpec {
            name: "mount",
            kind: ValueKind::Str,
            required: false,
            summary: "normal (default, sources across the picture) or transposed (sources down it)",
        },
        PropertySpec {
            name: "gate-order",
            kind: ValueKind::Str,
            required: false,
            summary: "sequential (default) or interleaved (odd gates forward over the first half, \
                      even gates backward over the second)",
        },
        PropertySpec {
            name: "refresh-ticks",
            kind: ValueKind::Uint,
            required: false,
            summary: "device-clock ticks an update holds BUSY high (default 0: never busy, no \
                      clock needed)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named SPI bus to attach to",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "which chip select on that bus (default 0)",
        },
    ],
    construct: |props| Ok(Box::new(Ssd16xx::new(props)?)),
};

/// The picture-owning half of the same class, for
/// [`host::display::panel`](crate::host::display::panel).
pub static SSD16XX_PANEL: PanelClass = PanelClass {
    name: CLASS_NAME,
    construct: |props| {
        let device = Arc::new(Ssd16xx::new(props)?);
        let panel = device.panel();
        Ok(Built {
            instance: device as Arc<dyn Instance>,
            panel,
        })
    },
};

/// Add [`SSD16XX_CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&SSD16XX_CLASS)
}

/// Bind [`SSD16XX_CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ssd16xx::new(props)?)))
}

/// What the validator should know about `solomon.ssd16xx`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("sources", ValueKind::Uint).range(8, MAX_SOURCES))
        .prop(PropSchema::new("gates", ValueKind::Uint).range(1, MAX_GATES))
        .prop(PropSchema::new("mount", ValueKind::Str).values(Mount::NAMES))
        .prop(PropSchema::new("gate-order", ValueKind::Str).values(GateOrder::NAMES))
        .prop(PropSchema::new("refresh-ticks", ValueKind::Uint))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .port(spi_pin::SCK_NAME, PortDir::In)
        .port(spi_pin::MOSI_NAME, PortDir::In)
        .port(spi_pin::CS_NAME, PortDir::In)
        .port(spi_pin::MISO_NAME, PortDir::Out)
        .port(pin::DC, PortDir::In)
        .port(pin::RES, PortDir::In)
        .port(pin::BUSY, PortDir::Out)
}

#[cfg(test)]
mod tests;
