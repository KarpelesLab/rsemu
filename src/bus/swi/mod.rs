//! SWI: Microchip CryptoAuthentication's **single-wire interface**, one
//! self-clocked line with a UART at the host end.
//!
//! # The specification
//!
//! Two openly published Microchip data sheets, cited by section throughout:
//! **ATECC608B-TFLXTLS** (DS40002249B) chapter 8, *Single-Wire Interface*, and
//! **ATSHA204A** (DS40002025A) chapter 5, which documents the identical wire
//! and is the one that writes the token byte values and the bit order down.
//! Neither carries a confidentiality marking. **CryptoAuthLib was not opened**
//! — it is not permissively licensed, whatever `ROADMAP.md`'s issue text once
//! said — and no emulator was consulted (`ROADMAP.md` §1).
//!
//! # Why this is not [`crate::bus::i2c`] and not a GPIO
//!
//! SWI is one wire, `SDA`, and there is no clock on it at all: it is
//! *asynchronously timed*, and the receiver recovers the bit from pulse widths
//! (DS40002249B §8). There is no address, no acknowledge and no STOP. What
//! there is, is a UART:
//!
//! > The bit timings are designed to permit a standard UART running at
//! > 230.4 kBaud to transmit and receive the tokens efficiently. Each byte
//! > transmitted or received by the UART corresponds to a single bit received
//! > or transmitted by the device. (DS40002249B §8.1)
//!
//! > The UART must be set to seven data bits, no parity and one Stop bit.
//! > (DS40002249B §9.3.2, note 1)
//!
//! So **the unit of this fabric is one UART frame**, and one frame carries one
//! logical *bit*. That is why [`Token`] is a byte and [`Flag`] is not: a flag
//! is eight tokens, which is to say eight frames.
//!
//! ```text
//!   host UART TX ─┐                       ┌─ ATECC SDA
//!                 ├──────[ 1 kΩ ]─────────┤
//!   host UART RX ─┘                       └─ (SCL is a GPIO, §8.4)
//!
//!   0x7f ─► one       0x7d ─► zero       0x00 slowly ─► wake
//!   eight tokens, LSb first, make a flag or a byte of a group
//! ```
//!
//! # The hierarchy (DS40002249B §8)
//!
//! * **Tokens** — one data bit, or the wake event. [`Token`].
//! * **Flags** — eight tokens saying what comes next. [`Flag`].
//! * **Groups** — `count | packet… | CRC-16[2]`, following a command or
//!   transmit flag. Byte for byte *the same group the I²C face carries*
//!   (DS40002249B §4.1), which is the whole point: a device model implements
//!   the packet layer once.
//! * **Packets** — the command's own parameters, which belong to the device.
//!
//! # The wake is arithmetic, not a special call
//!
//! A wake is a low pulse of at least tWLO on the same wire, and a host makes
//! one by sending `0x00` *slowly*:
//!
//! > The Wake condition requires that either the system processor manually
//! > drive the SDA pin low for tWLO, or a data byte of 0x00 be transmitted at
//! > a clock rate sufficiently slow so that SDA is low for a minimum period of
//! > tWLO. (DS40002249B §7.1.1)
//!
//! At 7N1 a `0x00` frame holds the line low for the start bit plus seven data
//! bits — eight bit times. At the 230.4 kBaud the tokens use that is 34.7 µs,
//! which is **less** than the 60 µs tWLO the part wants, so a driver drops the
//! baud rate to wake (69.4 µs at 115.2 kBaud) and puts it back. This link
//! therefore carries the frame's **longest low time in nanoseconds** alongside
//! every token ([`SwiLink::low_ns`]) and lets the device decide what is a wake,
//! which is what the silicon does. Nothing here hard-codes tWLO; that is a
//! parameter of the part, not of the wire.
//!
//! # What this fabric does not model, deliberately
//!
//! * **The echo.** A real host ties TX and RX together through a resistor, so
//!   its UART receives everything it sends (§8.5). That is a property of the
//!   *wiring*, and every driver discards it. [`SwiLink::recv`] answers what the
//!   **device** drove, so a test reads what the part said rather than what it
//!   just asked; a UART model that has a half-duplex mode hears its own frames
//!   by that mode, as `st.usart` does.
//! * **Edges.** This fabric carries frames, because SWI's own data sheet
//!   defines the timings as UART frames. A guest that bit-bangs the wire on a
//!   GPIO reaches the part through the part's own pin instead: the ATECC
//!   model decodes the edges on a single-wire part's `sda` into the same
//!   tokens and drives its answer back on it
//!   (`dev::atmel::atecc`, "The single wire on a pin"). The
//!   timings live with the part, as tWLO does here.
//! * **Time.** Like [`crate::bus::i2c::I2cBus`], this fabric holds no clock:
//!   *time belongs to the host*, which is the only end with a baud generator.
//!   A UART model that drives this link charges its own scheduler a frame time
//!   per frame, and pulls the part's tokens at the instants they are on the
//!   line: [`TURNAROUND_NS`] after its last frame, then one
//!   [`TOKEN_FRAME_PS`] apart.
//!
//!   What the fabric does carry, when the host end can say, is **when** each
//!   token began on the line ([`SwiLink::deliver_at`]). A UART model hands
//!   the link its frames from inside its own catch-up, which reaches the
//!   part wherever the scheduler last left it — up to a round from the
//!   instant the frame was on the wire, and the same place for every frame
//!   one catch-up delivers. A part that stamps a token with its own position
//!   then sees the tokens of one flag zero or two frames apart, and a rule
//!   that tells the gap between two flags from the gap inside one by that
//!   distance misframes (rsemu #225). So the instant travels with the token,
//!   measured from the one point both ends' clocks agree on without a lock:
//!   the position the scheduler last published for every lazily-advanced
//!   device at once ([`crate::core::sched::LazyHandle::present_tick`]), in
//!   picoseconds, which each end converts with its own rate.
//!
//! # A real UART on the line
//!
//! [`SwiLink::send`] assumes the host sends each token as a 7N1 frame of its
//! own value. A UART model knows better — the format and rate the guest
//! programmed — so it builds the [`UartFrame`] the line carries, hands the
//! part the tokens a 7N1 receiver at [`BAUD`] samples out of it
//! ([`UartFrame::tokens`], [`SwiLink::deliver`]), and turns each token the part
//! drives back into what *its* receiver samples ([`receive`]). That is what
//! makes a mis-clocked driver fail as it does on silicon: `0x7F` at
//! 115.2 kBaud is not a one, and a receiver at the wrong rate sees framing
//! errors and noise.
//!
//! # Finding each other
//!
//! As in [`crate::bus::i2c::buses`]: a named rendezvous table, [`links`], since
//! a machine description can only hand two independently constructed objects a
//! *name*. The in-tree host end is `st.usart` with `swi = "<link>"` (under
//! `timing = "brr"`, with its `kernel-hz`); a test or a downstream driver can
//! also drive a link directly. The device end is the ATECC model's
//! single-wire face.

#[cfg(test)]
mod tests;

use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::error::{Error, Result};
use crate::core::sync::{LockRank, Mutex};

// ---------------------------------------------------------------------------
// Where this module sits in the lock ladder
// ---------------------------------------------------------------------------

/// The rank a [`SwiLink`]'s own state takes.
///
/// The same band [`crate::bus::i2c::FABRIC_RANK`] and
/// [`crate::bus::spi::FABRIC_RANK`] sit in, one step further along so all three
/// can appear in one machine without their ladders colliding, and — for the
/// reason those two record — **not** [`LockRank::BUS`], which a CPU core is
/// already holding by the time an MMIO write reaches a device.
///
/// ```text
///   CPU session (BUS 0x4000)
///     → SwiLink (0x4600, here)
///       → the device's own state (DEVICE 0x5000)
/// ```
pub const FABRIC_RANK: LockRank = LockRank::new(0x4600);

// ---------------------------------------------------------------------------
// The wire's symbols
// ---------------------------------------------------------------------------

/// The token rate the part's timings are designed for (DS40002249B §8.1).
pub const BAUD: u64 = 230_400;

/// Bit times in one frame: one start, seven data, one stop (DS40002249B §9.3.2
/// note 1 — "seven data bits, no parity and one Stop bit").
pub const FRAME_BITS: u64 = 9;

/// How many tokens carry one byte, flag or group byte alike (DS40002025A §5,
/// "8 I/O tokens would be needed to create a single byte of data").
pub const TOKEN_BITS: u32 = 8;

/// One UART frame on the wire: a single logical bit, or the wake event.
///
/// The values are DS40002025A Table 5-1's, which is the data sheet that writes
/// the UART side down: `0x7F` a one, `0x7D` a zero, `0x00` slowly a wake. Only
/// the low **seven** bits are transmitted at 7N1, so bit 7 is not on the wire
/// and is ignored here.
///
/// An extensible enumeration rather than a Rust `enum` (`CLAUDE.md`, "Type
/// conventions"): the data sheet reserves every other value, and a model that
/// could not *hold* a reserved one could not be handed a malformed stream.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Token(pub u8);

impl Token {
    /// A logic zero (DS40002025A Table 5-1): start low, one high bit, then the
    /// second low pulse the receiver measures.
    pub const ZERO: Token = Token(0x7d);

    /// A logic one (DS40002025A Table 5-1): the start pulse and nothing else.
    pub const ONE: Token = Token(0x7f);

    /// The wake token (DS40002025A Table 5-1): every bit of the frame low but
    /// the stop bit, which is a wake **only if the baud rate makes it long
    /// enough** — see the module docs.
    pub const WAKE: Token = Token(0x00);

    /// A frame the part could not read as a token at its own rate: its stop
    /// bit was low where the part sampled it, or the low pulse that began it
    /// was shorter than half a token bit.
    ///
    /// What a host end reports for a frame sent at the wrong baud rate or
    /// width ([`UartFrame::tokens`]). Bit 7 is never on a 7N1 wire, so this
    /// value cannot be confused with anything a well-formed frame carries,
    /// and [`Token::bit`] answers `None` for it as for every reserved value.
    pub const MALFORMED: Token = Token(0x80);

    /// The token carrying `bit`.
    #[must_use]
    #[inline]
    pub const fn of(bit: bool) -> Token {
        if bit { Token::ONE } else { Token::ZERO }
    }

    /// The bit this token carries, or `None` for anything the data sheet does
    /// not define — which is not an error here, only something the *device*
    /// has an answer to (DS40002249B §8.3.1).
    #[must_use]
    #[inline]
    pub const fn bit(self) -> Option<bool> {
        match self.0 & 0x7f {
            0x7f => Some(true),
            0x7d => Some(false),
            _ => None,
        }
    }

    /// The longest run of bit times this frame holds the line low, at 7N1.
    ///
    /// Start bit, then the seven data bits least-significant first, then the
    /// stop bit which is always high. This is the only thing that distinguishes
    /// a wake from a data token, and it is arithmetic on the frame rather than
    /// a table: `0x00` is eight, every legal data token is one.
    #[must_use]
    pub const fn low_bits(self) -> u64 {
        // The start bit is low, and is where the run begins.
        let mut run: u64 = 1;
        let mut longest: u64 = 1;
        let mut i = 0;
        while i < 7 {
            if (self.0 >> i) & 1 == 0 {
                run += 1;
                if run > longest {
                    longest = run;
                }
            } else {
                run = 0;
            }
            i += 1;
        }
        longest
    }

    /// How long this frame holds the line low, in nanoseconds, at `baud`.
    ///
    /// Integer nanoseconds, never seconds in a float (`CLAUDE.md`,
    /// "Determinism"). A `baud` of zero answers zero rather than dividing by
    /// it; [`SwiLink::set_baud`] refuses one in the first place.
    #[must_use]
    pub const fn low_ns(self, baud: u64) -> u64 {
        if baud == 0 {
            return 0;
        }
        self.low_bits().saturating_mul(1_000_000_000) / baud
    }
}

impl fmt::Debug for Token {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.bit() {
            Some(true) => f.write_str("Token::ONE"),
            Some(false) => f.write_str("Token::ZERO"),
            None if self.0 == 0 => f.write_str("Token::WAKE"),
            None if self.0 == 0x80 => f.write_str("Token::MALFORMED"),
            None => write!(f, "Token({:#04x})", self.0),
        }
    }
}

/// The eight-token byte that opens every transaction (DS40002249B Table 8-1).
///
/// > The system is always host, so before any I/O transaction, the system must
/// > send an eight bit flag to the device to indicate the I/O operation that
/// > will be subsequently performed.
///
/// An extensible enumeration for the same reason [`Token`] is one: "All other
/// values are reserved and must not be used", and a model is handed them.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Flag(pub u8);

impl Flag {
    /// `0x77` — a command group follows (DS40002249B Table 8-1).
    pub const COMMAND: Flag = Flag(0x77);

    /// `0x88` — turn the bus around; the device transmits its response group
    /// after tTURNAROUND (DS40002249B Table 8-1, §8.2 "Transmit Flag").
    pub const TRANSMIT: Flag = Flag(0x88);

    /// `0xBB` — go to idle: the I/O buffer is flushed, `TempKey` survives
    /// (DS40002249B Table 8-1, §8.2 "Idle Flag").
    pub const IDLE: Flag = Flag(0xbb);

    /// `0xCC` — go to sleep: a complete reset of the volatile state
    /// (DS40002249B Table 8-1, §8.2 "Sleep Flag").
    pub const SLEEP: Flag = Flag(0xcc);

    /// Every flag the data sheet defines, in value order.
    pub const ALL: [Flag; 4] = [Flag::COMMAND, Flag::TRANSMIT, Flag::IDLE, Flag::SLEEP];

    /// What this flag is called, or `"reserved"`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self.0 {
            0x77 => "command",
            0x88 => "transmit",
            0xbb => "idle",
            0xcc => "sleep",
            _ => "reserved",
        }
    }
}

impl fmt::Debug for Flag {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Flag::{}({:#04x})", self.name(), self.0)
    }
}

/// The tokens that carry `byte`, least-significant bit first.
///
/// > Flags are always transmitted LSb first. (DS40002025A §5)
///
/// The group's bytes ride the same eight-token mechanism, so they go the same
/// way round — which is also the order this family's CRC-16 feeds its input
/// (DS40002249B §4.1), as a wire that sends LSb first would make natural.
#[must_use]
pub fn tokens_of(byte: u8) -> [Token; TOKEN_BITS as usize] {
    let mut out = [Token::ZERO; TOKEN_BITS as usize];
    let mut i = 0;
    while i < TOKEN_BITS as usize {
        out[i] = Token::of((byte >> i) & 1 != 0);
        i += 1;
    }
    out
}

// ---------------------------------------------------------------------------
// A real UART on the line
// ---------------------------------------------------------------------------

/// Picoseconds in a second: the unit the line's arithmetic is done in, so a
/// bit time at any rate a UART can make is an integer with room to spare and
/// no float comes near the time path (`CLAUDE.md`, "Determinism").
pub const PS_PER_SECOND: u64 = 1_000_000_000_000;

/// One bit time at `baud`, in picoseconds. Zero for a rate of zero.
#[must_use]
pub const fn bit_ps(baud: u64) -> u64 {
    match PS_PER_SECOND.checked_div(baud) {
        Some(ps) => ps,
        None => 0,
    }
}

/// How long the part takes to drive one token back: a whole 7N1 frame at the
/// token rate, start, seven data bits and the stop bit, in picoseconds
/// (DS40002249B §8.1: the bit timings are "designed to permit a standard UART
/// running at 230.4 kBaud to … receive the tokens").
pub const TOKEN_FRAME_PS: u64 = FRAME_BITS * bit_ps(BAUD);

/// tTURNAROUND: how long after the last token of a transmit flag the part
/// starts driving its answer, in nanoseconds (DS40002249B §8.2 "Transmit
/// Flag": "wait for a bus turnaround time and then start transmitting").
///
/// 64 µs. The value is the one the Coldcard SE1 interface comment on rsemu
/// #27 gives (§2, "What the chip side must do", item 5): a host flushes its
/// receiver after the flag to drop its own echo, and an answer that started
/// sooner than that would race the flush. A host end charges it before the
/// first frame it receives after one it sent.
pub const TURNAROUND_NS: u64 = 64_000;

/// One frame as a real UART puts it on the line: its data field, how wide
/// that is, its stop bits and the bit time it was sent at.
///
/// The host end of [`SwiLink`] when the host is a UART model rather than a
/// test: a frame is what the line carries *given the format and the baud
/// rate the guest programmed*, and the part reads tokens out of it by
/// sampling at its own rate ([`UartFrame::tokens`]). That is what makes a
/// mis-clocked driver fail the way it does on silicon — `0x7F` sent at
/// 115.2 kBaud has a start bit two token bits long, and the part sees a
/// malformed token rather than a one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UartFrame {
    /// The data field, least significant bit first on the wire, parity bit
    /// (if any) included as its top bit.
    pub data: u16,
    /// How many bits the data field is: 7, 8 or 9.
    pub data_bits: u32,
    /// Stop bits, in half bits: 1 is half a stop bit, 2 one, 3 one and a
    /// half, 4 two.
    pub stop_half_bits: u32,
    /// One bit time, in picoseconds.
    pub bit_ps: u64,
}

impl UartFrame {
    /// The frame as levels and durations: `(high, picoseconds)`, adjacent
    /// runs of one level merged, idle (high) before and after.
    fn waveform(&self) -> Vec<(bool, u64)> {
        let mut out: Vec<(bool, u64)> = Vec::with_capacity(12);
        let mut push = |level: bool, ps: u64| match out.last_mut() {
            Some((last, len)) if *last == level => *len += ps,
            _ => out.push((level, ps)),
        };
        push(false, self.bit_ps);
        for i in 0..self.data_bits {
            push((self.data >> i) & 1 != 0, self.bit_ps);
        }
        push(true, self.bit_ps * u64::from(self.stop_half_bits) / 2);
        out
    }

    /// How long this frame holds the line low at a stretch, at most, in
    /// nanoseconds — which is what decides a wake (DS40002249B §8.1).
    #[must_use]
    pub fn low_ns(&self) -> u64 {
        self.waveform()
            .iter()
            .filter(|(high, _)| !high)
            .map(|(_, ps)| *ps)
            .max()
            .unwrap_or(0)
            / 1_000
    }

    /// What a part sampling the line at the token rate reads out of this
    /// frame: each token, with the low time the part measured for it.
    ///
    /// The part is modelled as a 7N1 receiver at [`BAUD`]: a falling edge
    /// starts a token, each of its nine bits is sampled in the middle of its
    /// token-rate bit time, and a stop bit sampled low, or a start pulse
    /// shorter than half a bit, makes the token [`Token::MALFORMED`]. That is
    /// the token definition DS40002249B §8.1 and DS40002025A Table 5-1 give
    /// in UART terms, applied to whatever the host actually sent; a frame at
    /// the token rate and width reads back exactly as its value. The low time
    /// is the longest low run that starts inside the token, measured whole, so
    /// a slow `0x00` that outlasts its token still reports every nanosecond of
    /// its low pulse — the part decides from that whether it was a wake.
    ///
    /// After a token's stop bit the part looks for the next falling edge, so
    /// a frame much slower than the token rate can carry more than one.
    #[must_use]
    pub fn tokens(&self) -> Vec<(Token, u64)> {
        self.token_edges()
            .into_iter()
            .map(|(token, low_ns, _)| (token, low_ns))
            .collect()
    }

    /// How long the frame holds the line, start bit to the end of its stop
    /// bits, in picoseconds.
    #[must_use]
    pub fn duration_ps(&self) -> u64 {
        self.waveform().iter().map(|(_, ps)| *ps).sum()
    }

    /// [`UartFrame::tokens`], each with where its falling edge lies: how many
    /// picoseconds after the frame's own start bit began.
    ///
    /// What a host end needs to tell the part *when* each token began
    /// ([`SwiLink::deliver_at`]): the first token begins with the frame, and
    /// a slow frame's later ones on their own falling edges.
    #[must_use]
    pub fn token_edges(&self) -> Vec<(Token, u64, u64)> {
        let wave = self.waveform();
        // The start of each run, and its level.
        let mut runs: Vec<(u64, u64, bool)> = Vec::with_capacity(wave.len());
        let mut at = 0u64;
        for (high, ps) in &wave {
            runs.push((at, at + ps, *high));
            at += ps;
        }
        let level = |t: u64| {
            runs.iter()
                .find(|(start, end, _)| t >= *start && t < *end)
                .is_none_or(|(_, _, high)| *high)
        };
        let part_bit = bit_ps(BAUD);
        let mut out = Vec::new();
        let mut ready = 0u64;
        // Every low run begins with a falling edge: the line is idle high
        // before the frame, and runs alternate.
        for &(edge, run_end, high) in &runs {
            if high || edge < ready {
                continue;
            }
            let window = edge + FRAME_BITS * part_bit;
            let low_ps = runs
                .iter()
                .filter(|(start, _, h)| !h && *start >= edge && *start < window)
                .map(|(start, end, _)| end - start)
                .max()
                .unwrap_or(0);
            let sample = |bit: u64| level(edge + bit * part_bit + part_bit / 2);
            let mut value = 0u8;
            for bit in 0..7u64 {
                value |= u8::from(sample(1 + bit)) << bit;
            }
            let start_ok = run_end - edge >= part_bit / 2;
            let stop_ok = sample(FRAME_BITS - 1);
            let token = if start_ok && stop_ok {
                Token(value)
            } else {
                Token::MALFORMED
            };
            out.push((token, low_ps / 1_000, edge));
            // Ready for the next start once the stop bit has been sampled.
            ready = edge + (FRAME_BITS - 1) * part_bit + part_bit / 2;
        }
        out
    }
}

/// What a UART receiver makes of one token the part drove, at its own bit
/// time and width.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Received {
    /// The data field as sampled, least significant bit first.
    pub data: u16,
    /// The stop bit was sampled low: a framing error.
    pub framing_error: bool,
    /// The samples inside one bit disagreed: noise.
    pub noise: bool,
}

/// What a UART receiving `data_bits`-bit frames at `bit_ps` reads when the
/// part drives `token` at the token rate.
///
/// The part's frame is 7N1 at [`BAUD`] with the line idle high after it. The
/// receiver starts on the token's falling edge and samples each of its own bit
/// times in the middle — or, with `three_samples`, at seven, eight and nine
/// sixteenths of the bit, takes the majority and reports a disagreement as
/// noise, which is what an STM32 USART does unless `CR3.ONEBIT` is set
/// (RM0351 Rev 11 §40.5.5, "Noise error"). A matching receiver reads the
/// token's value back; a mismatched one reads what its sampling instants
/// happen to land on, framing error included.
///
/// Each token is taken alone: a receiver whose frame is longer than the
/// part's samples idle line where the part's *next* token may already have
/// begun. Good enough to make a mis-clocked host fail, which is its purpose;
/// a host at the token rate never sees the difference.
#[must_use]
pub fn receive(token: Token, data_bits: u32, bit_ps: u64, three_samples: bool) -> Received {
    let part_bit = self::bit_ps(BAUD);
    let level = |t: u64| -> bool {
        let bit = t / part_bit;
        match bit {
            0 => false,
            1..=7 => (token.0 >> (bit - 1)) & 1 != 0,
            _ => true,
        }
    };
    let mut noise = false;
    let mut sample = |bit: u64| -> bool {
        let base = bit * bit_ps;
        if three_samples {
            let a = level(base + bit_ps * 7 / 16);
            let b = level(base + bit_ps * 8 / 16);
            let c = level(base + bit_ps * 9 / 16);
            if a != b || b != c {
                noise = true;
            }
            (u8::from(a) + u8::from(b) + u8::from(c)) >= 2
        } else {
            level(base + bit_ps / 2)
        }
    };
    let _start = sample(0);
    let mut data = 0u16;
    for bit in 0..u64::from(data_bits) {
        data |= u16::from(sample(1 + bit)) << bit;
    }
    let stop = sample(1 + u64::from(data_bits));
    Received {
        data,
        framing_error: !stop,
        noise,
    }
}

// ---------------------------------------------------------------------------
// The device seam
// ---------------------------------------------------------------------------

/// A part listening on a single wire.
///
/// One call per UART frame in each direction, because on this bus a frame *is*
/// a bit. A device implements this beside its [`crate::bus::i2c::I2cSlave`]
/// face and shares one packet layer between them, which is what the ATECC
/// model does.
pub trait SwiSlave: Send + Sync + fmt::Debug {
    /// A frame arrived from the host.
    ///
    /// `low_ns` is how long that frame held the line low, which is the only
    /// thing distinguishing a wake from a data token (DS40002249B §8.1). The
    /// device compares it against its own tWLO; the wire does not know one.
    fn token(&self, token: Token, low_ns: u64);

    /// A frame arrived from the host, which says when it began on the line.
    ///
    /// `from_present_ps` is the token's falling edge in picoseconds after
    /// the position the scheduler last published for every lazily-advanced
    /// device ([`crate::core::sched::LazyHandle::present_tick`]) — negative
    /// for a token that began before it, which is the usual case: a host
    /// end delivers its frames from its own catch-up, after they ended. Both
    /// ends' published positions are the same instant, so the device takes
    /// its own and adds this at its own rate; where its own position is is
    /// beside the point (module docs, *Time*).
    ///
    /// The default forgets the instant, which is what a part that does not
    /// time its input wants.
    fn token_at(&self, token: Token, low_ns: u64, from_present_ps: i64) {
        let _ = from_present_ps;
        self.token(token, low_ns);
    }

    /// The next frame the device drives back, if it is transmitting.
    ///
    /// `None` means the line is idle — which, to a real host, is a UART that
    /// receives nothing.
    fn next_token(&self) -> Option<Token>;

    /// The same, without consuming it.
    ///
    /// The `MemAttrs::debug` rule as it applies to a bus (`CLAUDE.md`,
    /// "Devices"): a monitor's look must not advance the response.
    fn peek_token(&self) -> Option<Token> {
        None
    }
}

// ---------------------------------------------------------------------------
// The fabric
// ---------------------------------------------------------------------------

/// One single-wire link: a host UART and the one part on the other end.
///
/// **Point to point.** There is no address on this wire and no acknowledge, so
/// two parts on one line could not be told apart; [`attach`](SwiLink::attach)
/// refuses a second.
pub struct SwiLink {
    inner: Mutex<Inner>,
}

/// Everything the link tracks, under one lock.
struct Inner {
    slave: Option<Arc<dyn SwiSlave>>,
    /// The host UART's baud rate, which decides how long a frame holds the
    /// line low and therefore what counts as a wake.
    baud: u64,
    /// Frames the host has sent, for a machine that wants to see the traffic.
    sent: u64,
}

impl fmt::Debug for SwiLink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("SwiLink");
        match self.inner.try_lock() {
            Some(inner) => s
                .field("attached", &inner.slave.is_some())
                .field("baud", &inner.baud)
                .field("sent", &inner.sent),
            None => s.field("state", &"<in use>"),
        };
        s.finish()
    }
}

impl Default for SwiLink {
    fn default() -> SwiLink {
        SwiLink::new()
    }
}

impl SwiLink {
    /// An empty link at the data sheet's [`BAUD`].
    #[must_use]
    pub fn new() -> SwiLink {
        SwiLink {
            inner: Mutex::with_rank(
                FABRIC_RANK,
                Inner {
                    slave: None,
                    baud: BAUD,
                    sent: 0,
                },
            ),
        }
    }

    /// Put the one part on the wire.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if something is already on it.
    pub fn attach(&self, slave: Arc<dyn SwiSlave>) -> Result<()> {
        let mut inner = self.inner.lock();
        if inner.slave.is_some() {
            return Err(Error::Config {
                at: alloc::string::String::from("swi link"),
                message: alloc::string::String::from(
                    "a single-wire link carries one device: there is no address on this wire, so \
                     a second part could never be told from the first",
                ),
            });
        }
        inner.slave = Some(slave);
        Ok(())
    }

    /// Whether a part is on the wire.
    #[must_use]
    pub fn is_attached(&self) -> bool {
        self.inner.lock().slave.is_some()
    }

    /// The host UART's baud rate.
    #[must_use]
    pub fn baud(&self) -> u64 {
        self.inner.lock().baud
    }

    /// Set the host UART's baud rate.
    ///
    /// This is a real knob, not a formality: a host wakes the part by dropping
    /// to a rate at which a `0x00` frame is low for tWLO and putting it back
    /// afterwards (module docs, DS40002249B §7.1.1).
    ///
    /// # Errors
    ///
    /// [`Error::Config`] for a rate of zero.
    pub fn set_baud(&self, baud: u64) -> Result<()> {
        if baud == 0 {
            return Err(Error::Config {
                at: alloc::string::String::from("swi link"),
                message: alloc::string::String::from(
                    "`baud` is 0; a self-clocked wire is timed by the host's UART and a rate of \
                     zero has no frame",
                ),
            });
        }
        self.inner.lock().baud = baud;
        Ok(())
    }

    /// How long `token` holds the line low at this link's current baud rate.
    #[must_use]
    pub fn low_ns(&self, token: Token) -> u64 {
        token.low_ns(self.inner.lock().baud)
    }

    /// How many frames the host has transmitted.
    #[must_use]
    pub fn sent(&self) -> u64 {
        self.inner.lock().sent
    }

    /// The host UART transmits one frame.
    ///
    /// The lock is released before the device is called (`CLAUDE.md`, the
    /// re-entrancy contract): the part reaches its own clock domain from
    /// inside, and a link that still held its lock would be in the way.
    pub fn send(&self, token: Token) {
        let (slave, baud) = {
            let mut inner = self.inner.lock();
            inner.sent = inner.sent.saturating_add(1);
            (inner.slave.clone(), inner.baud)
        };
        if let Some(slave) = slave {
            slave.token(token, token.low_ns(baud));
        }
    }

    /// A host end that knows its own line hands the part one token, with the
    /// low time it measured.
    ///
    /// [`send`](SwiLink::send) works the low time out from this link's baud
    /// rate and assumes a 7N1 frame of the token's value; a UART model knows
    /// better — the rate and width the guest programmed — and reads its
    /// tokens out of the frame itself ([`UartFrame::tokens`]). The link's own
    /// baud rate plays no part here.
    pub fn deliver(&self, token: Token, low_ns: u64) {
        let slave = {
            let mut inner = self.inner.lock();
            inner.sent = inner.sent.saturating_add(1);
            inner.slave.clone()
        };
        if let Some(slave) = slave {
            slave.token(token, low_ns);
        }
    }

    /// [`deliver`](SwiLink::deliver) from a host end that knows when the
    /// token began on the line: `from_present_ps` picoseconds after the
    /// position the scheduler last published ([`SwiSlave::token_at`]).
    ///
    /// The one a UART model inside a scheduled machine uses. Its frames
    /// reach the part from its catch-up, which is not when they were on the
    /// wire; stamped where the part stands instead, the tokens of one flag
    /// came out zero or two frames apart (rsemu #225).
    pub fn deliver_at(&self, token: Token, low_ns: u64, from_present_ps: i64) {
        let slave = {
            let mut inner = self.inner.lock();
            inner.sent = inner.sent.saturating_add(1);
            inner.slave.clone()
        };
        if let Some(slave) = slave {
            slave.token_at(token, low_ns, from_present_ps);
        }
    }

    /// The host UART receives one frame, if the part is driving one.
    #[must_use]
    pub fn recv(&self) -> Option<Token> {
        let slave = self.inner.lock().slave.clone();
        slave.and_then(|slave| slave.next_token())
    }

    /// Whether the part has a frame waiting, without taking it.
    #[must_use]
    pub fn pending(&self) -> bool {
        let slave = self.inner.lock().slave.clone();
        slave.and_then(|slave| slave.peek_token()).is_some()
    }

    /// Send a flag: eight tokens, least-significant bit first (DS40002025A §5).
    pub fn flag(&self, flag: Flag) {
        for token in tokens_of(flag.0) {
            self.send(token);
        }
    }

    /// Send the bytes of a group, eight tokens each.
    ///
    /// The caller sends [`Flag::COMMAND`] first; this is the group itself,
    /// which is byte for byte the I²C face's packet (DS40002249B §4.1).
    pub fn write_group(&self, bytes: &[u8]) {
        for byte in bytes {
            for token in tokens_of(*byte) {
                self.send(token);
            }
        }
    }

    /// Read a whole group back: the count byte says how long it is.
    ///
    /// `None` if the part stops driving part-way through, which is what a real
    /// host sees as its UART receiving nothing more — the device is busy, out
    /// of synchronisation, or asleep (DS40002249B §8.3.2).
    #[must_use]
    pub fn read_group(&self) -> Option<Vec<u8>> {
        let count = self.read_byte()?;
        let mut group = Vec::with_capacity(usize::from(count));
        group.push(count);
        for _ in 1..count {
            group.push(self.read_byte()?);
        }
        Some(group)
    }

    /// Eight tokens back from the part, as a byte.
    ///
    /// `None` if it stops driving, or drives something that is neither a one
    /// nor a zero — which it never does, but the type says so.
    #[must_use]
    pub fn read_byte(&self) -> Option<u8> {
        let mut byte = 0u8;
        for i in 0..TOKEN_BITS {
            let bit = self.recv()?.bit()?;
            byte |= u8::from(bit) << i;
        }
        Some(byte)
    }
}

// ---------------------------------------------------------------------------
// The rendezvous
// ---------------------------------------------------------------------------

/// The named table a host and a part meet through.
///
/// Exactly [`crate::bus::i2c::buses`]'s shape, for exactly its reason: a
/// machine description can hand two independently constructed objects a *name*
/// and nothing else. Both ends write `link = "swi0"`.
pub mod links {
    use super::SwiLink;
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;

    /// The kind an SWI link is filed under in a build's [`HostObjects`].
    pub const KIND: HostKind = HostKind::rendezvous("swi-link");

    /// The link `name` refers to in `hosts`, creating it on first mention.
    ///
    /// The **host** side of the rendezvous.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if another kind of host object is already open
    /// under that name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<SwiLink>> {
        hosts.open(KIND, name, SwiLink::new)
    }

    /// The link `name` refers to in the build these properties are being read
    /// for, creating it on first mention.
    ///
    /// The **device** side, called from `new(props)`. A `Props` that belongs to
    /// no build gets a private one, so a device a unit test constructed
    /// directly still works and simply meets nobody.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<SwiLink>> {
        props.host(KIND, name, SwiLink::new)
    }

    /// The link called `name`, if it has been opened.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<SwiLink>>> {
        hosts.get(KIND, name)
    }

    /// Forget `name`, reporting whether there was one.
    pub fn close(hosts: &HostObjects, name: &str) -> bool {
        hosts.close(KIND, name)
    }

    /// Every open name, in order.
    #[must_use]
    pub fn names(hosts: &HostObjects) -> Vec<String> {
        hosts.names(KIND)
    }
}
