//! An RP2350 UART (`UART0`, `UART1`; datasheet §12.1).
//!
//! The RP2350's UART is an ARM PrimeCell PL011, revision r1p5, and this
//! class is the tree's [`Pl011`] — by composition, not by copy — behind the
//! one thing the RP2350 adds in front of it.
//!
//! # The bus interposer (datasheet §2.1.3)
//!
//! A PL011 knows nothing of the XOR/SET/CLR aliases every RP2350 block
//! decodes at `+0x1000`/`+0x2000`/`+0x3000`. For the UARTs (and SPI and I2C)
//! the chip puts a *bus interposer* in front of the peripheral, which
//! "translates upstream atomic writes into downstream read-modify-write
//! sequences". So here, unlike in a native block, an alias write really is a
//! read of the register, the operation, and a write back.
//!
//! The read half is made **without side effects**. It would otherwise matter
//! for exactly one register: a read of `UARTDR` pops the receive FIFO, so an
//! alias write there would eat a received byte on its way to transmitting
//! one. The interposer's read uses a debug-attributed access, which the
//! PL011 answers by peeking. That is a deliberate deviation from the letter
//! of "read-modify-write" on a register no driver aliases; the registers
//! pico-sdk's `hardware_uart` reaches through aliases are `UARTCR`,
//! `UARTLCR_H`, `UARTIMSC`, `UARTIFLS` and `UARTDMACR`
//! (`hw_set_bits`/`hw_clear_bits`/`hw_write_masked`), all plain storage on
//! the read side, where the sequence is exact. For the write-only `UARTICR`
//! the read half is zero, so the SET alias clears the interrupts written and
//! the CLR alias clears none.
//!
//! A narrow write is replicated across the data bus before it reaches the
//! PL011 (§2.1.5), and a narrow read selects its bytes from the whole
//! register.
//!
//! # What differs from the bare PL011
//!
//! * `UARTPERIPHID2` (`0xfe8`) reads `0x34` — revision 3, r1p5 — as the
//!   RP2350 register listing gives it, where `uart.pl011` reports an earlier
//!   revision.
//! * No device-tree node is published: nothing on this chip reads one.
//!
//! Everything else is the PL011's, and its module documentation is the
//! reference: the same `port` property binds the character device (UART0 to
//! `console` on a Pico 2), the same `irq` output is the combined `UARTINTR`
//! (NVIC 33 for UART0, 34 for UART1), and the snapshot is the PL011's own.
//!
//! # The pins (datasheet §9.4, Table 677)
//!
//! `io` names the `rp.io-bank0` the UART's signals are on and `index` says
//! which UART this is, which is what decides the pins: function 2 carries
//! TX, RX, CTS and RTS on the four pins of a group, and function 11
//! (`UART_AUX`, new on the RP2350) TX and RX again on the group's last two.
//! With `io` given, the character port is what is connected to the far end
//! of whichever pins are muxed, and the UART reaches it **only through
//! them**:
//!
//! * **TX.** A character is offered to the port only if some pin selects
//!   this UART's TX and its pad passes the signal on — not isolated, output
//!   not disabled, no override in the way ([`PinFunction::carried`]). With
//!   no such pin the character is shifted out into nothing: `TXFF` and
//!   `BUSY` behave as ever and the port sees no byte. Firmware that forgets
//!   `gpio_set_function` gets silence, as on the part. The pin idles high
//!   and goes low for `UARTLCR_H.BRK`.
//! * **RX.** Characters are taken from the port only while some pin selects
//!   this UART's RX with its input buffer enabled; otherwise they wait in
//!   the port, as they do while the block is held in reset. A selected RX
//!   pin that something outside the chip *drives* — a wire into it, a level
//!   held on it — is a line the receiver decodes bit by bit: see "The RX
//!   waveform" below.
//! * **CTS, RTS.** `UARTFR.CTS` is the complement of the `nUARTCTS` pin — set
//!   with no pin selected, the OR of no inputs being zero (§9.4) — a change
//!   latches `CTSMRIS`, and with `UARTCR.CTSEN` set nothing is transmitted
//!   while the pin is high. `nUARTRTS` is driven low for `UARTCR.RTS` or
//!   `RTSEN` (the receive FIFO never fills against a port, so the automatic
//!   level is the asserted one).
//!
//! **The TX waveform, when somebody is watching.** A PL011 here has no baud
//!   timing (below), and a UART nobody watches at bit level stays that way:
//!   its TX pin shows the idle level and costs nothing. But while a TX pin
//!   is *observed* — a wire on it (a jumper to another pin), an enabled GPIO
//!   interrupt, a PIO state machine that samples it; see
//!   [`pins`](super::pins), "Waveforms" — the transmitter becomes a real
//!   shift register on that pin: start bit, `WLEN` data bits LSB first,
//!   parity as `PEN`/`EPS`/`SPS` say, one or two stop bits, each
//!   `(64 × IBRD + FBRD) / 4` cycles of clk_peri long, frames back to back
//!   while the FIFO supplies them. Every edge is an event on its own clk_sys
//!   cycle, a character stays in the FIFO (and `BUSY` stays set) until its
//!   last stop bit, and the port is given it then. That is exact enough for
//!   pico-examples' `uart_rx.pio` or a GPIO-interrupt receiver on a
//!   jumpered pin to decode. `clocks` names the `rp.clocks` whose clk_peri
//!   and clk_sys rates turn the divisor into bank ticks; without it the two
//!   are taken as equal.
//!
//! **The RX waveform.** A selected RX pin with something outside the chip
//!   driving it — a jumper from the other UART's TX, a PIO transmitter on
//!   another pin, a level held from the host side — is received the way a
//!   PL011 receives (DDI 0183 §2.4.3, without its sixteen-times
//!   oversampling): a falling edge on an idle line starts a frame, and the
//!   line is sampled in the middle of each bit time of *this* UART's own
//!   divisor — start bit, `WLEN` data bits, parity if `PEN`, the first stop
//!   bit. A start bit that is high at its middle is a glitch and no frame;
//!   a stop bit that is low is a framing error (`FE`, `FERIS`); a wrong
//!   parity bit a parity error (`PE`, `PERIS`); and a line still low a whole
//!   frame time after it fell is a **break** — one zero character with `BE`
//!   and `FE`, and nothing more until the line goes high again. So a
//!   transmitter at the wrong baud rate delivers what it would on the part:
//!   wrong characters and framing errors. The character enters the FIFO at
//!   the middle of its stop bit, on that cycle when anything on the bank is
//!   observed edge by edge (a jumper is), otherwise at the next register
//!   read or scheduler call after it. Characters from the port still arrive
//!   while the line idles high. The error bits a read of `UARTDR` returns
//!   are `UARTRSR`'s, as this PL011 model has always had them: they stand
//!   until `UARTECR` is written rather than travelling with each character.
//!
//! Not modelled on the pins: `OUTOVER` inversion as an inverted character
//!   stream (the pin shows the inverted waveform and the port gets nothing);
//!   the receiver's oversampling, so a glitch shorter than half a bit that
//!   misses the middle of a bit is not seen; a second start bit is looked
//!   for only at a falling edge, so a line that is low at the end of a
//!   frame with a framing error waits for its next edge.
//!
//! **The QSPI bank's pins** (Table 679). `qspi` names the `rp.io-qspi`, and
//!   the UART is then also on its pins: UART1 on DP, DM, SCLK and SS with
//!   function 2, UART0 on SD0–SD3, and with function 11 TX and RX on SCLK
//!   and SS (UART1) and SD2 and SD3 (UART0) — the last two being the boot
//!   ROM's UART boot pins (§5.8). There they decide connection only: a pad
//!   that carries TX reaches the port, a pin listening for RX lets the port
//!   in. No waveform is generated or decoded on that bank, and CTS and RTS
//!   are the user bank's alone.
//!
//! Without `io` the UART is as it was before pins existed: wired straight
//! to its port.
//!
//! # What that model does and does not do for pico-sdk
//!
//! * **No baud timing** (unless a TX pin is observed, above).
//!   `UARTIBRD`/`UARTFBRD` are stored and read back, and
//!   a byte is offered to the host the moment it is written. `clock-hz` is
//!   only what the PL011 would report to a device tree, so it is irrelevant
//!   here: clk_peri moving from the ROSC to 150 MHz changes nothing, and the
//!   `UARTLCR_H` write that latches the divisors on hardware
//!   (`uart_set_baudrate`'s dummy `hw_write_masked(lcr_h, 0, 0)`) is a
//!   read-modify-write that changes nothing.
//! * `UARTCR.UARTEN` and `TXE` do not gate transmission (the PL011 model's
//!   documented choice); `RXE` does gate reception.
//! * `UARTFR.BUSY` is set while the host has not taken a byte, which is what
//!   `uart_tx_wait_blocking` spins on; `TXFF` is real back pressure.
//! * The receive interrupts follow the FIFO level, with a receive timeout of
//!   zero bit periods, so an interrupt-driven `uart_getc` drains what
//!   arrived.
//! * The transmit interrupt is a level — FIFO at or below its trigger — where
//!   hardware raises it on the *transition*. Enabling `TXIM` on an idle UART
//!   interrupts at once.
//! * No parity or framing errors, and no modem lines but CTS and RTS.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.UART0`/`UART1` (bits 26 and 27;
//! [`resetin`]), which `uart_init` pulses before it programs
//! anything. Its rising edge is the PL011's own reset: every register back
//! to its reset value, both FIFOs emptied — a byte the host had not yet
//! taken is lost with them — and `irq` and both DMA requests dropped. While
//! the line is high the block reads zero, drops writes and **takes nothing
//! from the host**: a character that arrives waits in the port for the
//! receiver to exist again. The character port itself is the host's and is
//! not touched.
//!
//! # DMA requests
//!
//! The PL011 model stores `UARTDMACR` and does nothing with it, so the two
//! request lines are made here, from what the PL011 already reports:
//!
//! * `tx-dreq` — `UARTDMACR.TXDMAE` and the transmit FIFO not full
//!   (`UARTFR.TXFF` clear);
//! * `rx-dreq` — `UARTDMACR.RXDMAE` and the receive FIFO not empty
//!   (`UARTFR.RXFE` clear).
//!
//! Both are levels in the sense [`dma`](super::dma) defines — high means one
//! more transfer is good now — and are recomputed after every register
//! access and every scheduler call, so a DMA write that fills the FIFO drops
//! `tx-dreq` inside that write. They go to `dreq28`/`dreq29` (UART0) and
//! `dreq30`/`dreq31` (UART1). Hardware requests on the FIFO *watermarks*
//! and in single or burst form; with a FIFO that cannot be overrun that
//! difference is not observable. A line nobody wired costs nothing.
//!
//! Sources: the RP2350 datasheet §2.1.3 and §12.1; pico-sdk
//! `hardware_uart/uart.c` (BSD-3-Clause) for what firmware does with the
//! block. The PL011 itself is `dev::arm::pl011`, written from ARM DDI 0183.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::space::{MemAttrs, MemOps, MemResult, Region, RegionKind, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::arm::pl011::Pl011;
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::clocks::{Clock, Rates};
use crate::dev::rp2::pins::table::{self, Uart as Signal};
use crate::dev::rp2::pins::{
    FUNCSEL_UART, FUNCSEL_UART_AUX, PIN_BANK, PinBank, PinClient, PinFunction, PinWave,
};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
use crate::machine::{BindCtx, Instance};

const CLASS_NAME: &str = "rp.uart";

/// The snapshot is the PL011's, so this moves with that encoding.
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
/// 3: the chunk ends with the transmit line — the frame on the wire, if a
/// TX pin was being observed — and the receive line's break detector.
/// 4: and the frame the receiver is in the middle of.
const STATE_VERSION: u32 = 4;

/// The name of the interrupt output.
pub const IRQ_PIN: &str = "irq";

/// The transmit DMA request output (`DREQ_UARTn_TX`).
pub const TX_DREQ_PIN: &str = "tx-dreq";
/// The receive DMA request output (`DREQ_UARTn_RX`).
pub const RX_DREQ_PIN: &str = "rx-dreq";

/// `UARTDR`.
const UARTDR: u64 = 0x000;
/// `UARTFR` and its two FIFO flags.
const UARTFR: u64 = 0x018;
const FR_CTS: u32 = 1 << 0;
const FR_RXFE: u32 = 1 << 4;
const FR_TXFF: u32 = 1 << 5;
const UARTIBRD: u64 = 0x024;
const UARTFBRD: u64 = 0x028;
/// `UARTLCR_H` and the fields that shape a frame.
const UARTLCR_H: u64 = 0x02c;
const LCRH_BRK: u32 = 1 << 0;
const LCRH_PEN: u32 = 1 << 1;
const LCRH_EPS: u32 = 1 << 2;
const LCRH_STP2: u32 = 1 << 3;
const LCRH_SPS: u32 = 1 << 7;
/// `UARTCR` and the bits the pins care about.
const UARTCR: u64 = 0x030;
const CR_UARTEN: u32 = 1 << 0;
const CR_RTS: u32 = 1 << 11;
const CR_RTSEN: u32 = 1 << 14;
const CR_CTSEN: u32 = 1 << 15;
/// `CTSMRIS`: the nUARTCTS modem interrupt.
const INT_CTSM: u32 = 1 << 1;
/// `UARTDMACR` and its two enables.
const UARTDMACR: u64 = 0x048;
const DMACR_RXDMAE: u32 = 1 << 0;
const DMACR_TXDMAE: u32 = 1 << 1;

/// `UARTPERIPHID2`.
const UARTPERIPHID2: u64 = 0xfe8;
/// What it reads on an RP2350: revision 3 (r1p5), designer nibble 4.
const PERIPHID2_R1P5: u32 = 0x34;

/// One character on the TX pin: its bits in wire order — start, data LSB
/// first, parity, stop — and when each begins.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Frame {
    pattern: u32,
    nbits: u32,
    /// The bank tick the start bit falls on.
    start: u64,
    /// A bit lasts `num / den` bank ticks.
    num: u128,
    den: u128,
}

impl Frame {
    /// The tick bit `k` begins on; `nbits` is the end of the frame.
    fn time(&self, k: u32) -> u64 {
        self.start
            .saturating_add((u128::from(k) * self.num / self.den) as u64)
    }

    fn end(&self) -> u64 {
        self.time(self.nbits)
    }

    fn bit(&self, k: u32) -> bool {
        k >= self.nbits || (self.pattern >> k) & 1 != 0
    }

    /// The line level at `tick`, and the tick it is next worth looking at:
    /// the next edge, or the end of the frame.
    fn at(&self, tick: u64) -> (bool, Option<u64>) {
        if tick < self.start {
            return (true, Some(self.start));
        }
        let guess = u128::from(tick - self.start) * self.den / self.num.max(1);
        let mut k = guess.min(u128::from(self.nbits)) as u32;
        while k < self.nbits && self.time(k + 1) <= tick {
            k += 1;
        }
        while k > 0 && self.time(k) > tick {
            k -= 1;
        }
        if k >= self.nbits {
            return (true, None);
        }
        let level = self.bit(k);
        let mut next = k + 1;
        while next < self.nbits && self.bit(next) == level {
            next += 1;
        }
        (level, Some(self.time(next)))
    }
}

/// The registers that shape what is on the pins, as last written.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Config {
    lcr_h: u32,
    cr: u32,
    ibrd: u32,
    fbrd: u32,
}

impl Config {
    /// How many bits a frame is, start and stop included.
    fn frame_bits(&self) -> u32 {
        1 + 5
            + ((self.lcr_h >> 5) & 3)
            + u32::from(self.lcr_h & LCRH_PEN != 0)
            + if self.lcr_h & LCRH_STP2 != 0 { 2 } else { 1 }
    }

    /// `byte` as its bits on the wire, first bit in bit 0.
    fn pattern(&self, byte: u8) -> u32 {
        let width = 5 + ((self.lcr_h >> 5) & 3);
        let data = u32::from(byte) & ((1 << width) - 1);
        // The start bit is the zero in bit 0.
        let mut pattern = data << 1;
        let mut at = 1 + width;
        if self.lcr_h & LCRH_PEN != 0 {
            pattern |= u32::from(self.parity(data)) << at;
            at += 1;
        }
        // The stop bits are ones.
        pattern | (0b11 << at)
    }

    /// The parity bit that goes with `data`, as `EPS` and `SPS` say.
    fn parity(&self, data: u32) -> bool {
        let even = self.lcr_h & LCRH_EPS != 0;
        if self.lcr_h & LCRH_SPS != 0 {
            // Stick parity: the complement of EPS.
            !even
        } else {
            // Even parity makes the number of ones even.
            (data.count_ones() % 2 == 1) == even
        }
    }
}

/// One character arriving on the RX pin: where its start bit fell, this
/// UART's bit time when it did, and the levels sampled so far.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct RxFrame {
    /// The bank tick of the falling edge.
    start: u64,
    /// A bit lasts `num / den` bank ticks.
    num: u128,
    den: u128,
    /// `UARTLCR_H` as the frame began: its shape.
    lcr_h: u32,
    /// The samples taken, the start bit's in bit 0, and how many.
    samples: u32,
    taken: u32,
    /// The line's level since the last edge.
    level: bool,
}

impl RxFrame {
    /// Which sample is the first stop bit's: after the start bit, the data
    /// and the parity.
    fn stop(&self) -> u32 {
        1 + 5 + ((self.lcr_h >> 5) & 3) + u32::from(self.lcr_h & LCRH_PEN != 0)
    }

    /// The tick sample `k` is taken on: the middle of bit `k`.
    fn sample_time(&self, k: u32) -> u64 {
        self.start
            .saturating_add((u128::from(2 * k + 1) * self.num / (2 * self.den)) as u64)
    }

    /// The tick the frame is complete on: the middle of its stop bit.
    fn end(&self) -> u64 {
        self.sample_time(self.stop())
    }

    /// Take every sample due by `now` at the level the line has had, then
    /// note that it is at `level` from here.
    fn advance(&mut self, now: u64, level: bool) {
        while self.taken <= self.stop() && self.sample_time(self.taken) <= now {
            self.samples |= u32::from(self.level) << self.taken;
            self.taken += 1;
        }
        self.level = level;
    }

    fn complete(&self) -> bool {
        self.taken > self.stop()
    }
}

/// The transmit and receive lines, as the pins have them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Line {
    /// Where the pump under way stands on the bank's clock.
    now: u64,
    /// The end of a frame that completed during the pump under way: the
    /// next character was already waiting, and starts there.
    chain: Option<u64>,
    /// The character on the TX pin, while a TX pin is observed.
    frame: Option<Frame>,
    /// The character at the head of the FIFO has been on the wire and the
    /// host has not taken it yet.
    owed: bool,
    cfg: Config,
    /// A bit time in bank ticks, as a fraction. Derived.
    period: Option<(u128, u128)>,
    /// Since when a selected RX pin has been held low from outside.
    rx_low_since: Option<u64>,
    /// That low has already been received as a break.
    broke: bool,
    /// The character the receiver is in the middle of.
    rx: Option<RxFrame>,
    /// The RX line was last seen low: the next start bit needs an edge.
    rx_space: bool,
    /// A frame of nothing but zeros, stop bit included, has been sampled
    /// and not yet delivered: a break if the line stays low to the end of
    /// the frame time, a zero with a framing error if it rises first.
    rx_zeros: bool,
}

/// Where a UART's signals are: the bank, its two pin functions and the pins
/// each signal is on in them (`[function 2, function 11]`).
#[derive(Debug)]
struct Pins {
    bank: Arc<PinBank>,
    main: Arc<PinFunction>,
    aux: Arc<PinFunction>,
    tx: [u64; 2],
    rx: [u64; 2],
    cts: u64,
    rts: u64,
    rates: Option<Arc<Rates>>,
}

/// The UART's signals on the QSPI bank (Table 679): connection only.
#[derive(Debug)]
struct QspiPins {
    main: Arc<PinFunction>,
    aux: Arc<PinFunction>,
    tx: [u64; 2],
    rx: [u64; 2],
}

impl QspiPins {
    fn tx_carried(&self) -> bool {
        (self.main.carried() & self.tx[0]) | (self.aux.carried() & self.tx[1]) != 0
    }

    fn rx_listening(&self) -> bool {
        (self.main.listening() & self.rx[0]) | (self.aux.listening() & self.rx[1]) != 0
    }
}

impl Pins {
    /// Whether a pad carries TX to the outside.
    fn tx_carried(&self) -> bool {
        (self.main.carried() & self.tx[0]) | (self.aux.carried() & self.tx[1]) != 0
    }

    /// Whether somebody observes a TX pin edge by edge.
    fn tx_watched(&self) -> bool {
        (self.main.watched() & self.tx[0]) | (self.aux.watched() & self.tx[1]) != 0
    }

    fn tx_selected(&self) -> u64 {
        (self.main.selected() & self.tx[0]) | (self.aux.selected() & self.tx[1])
    }

    /// The pins RX is the OR of.
    fn rx_listening(&self) -> u64 {
        (self.main.listening() & self.rx[0]) | (self.aux.listening() & self.rx[1])
    }

    /// One bit time in bank ticks — clk_sys cycles — as a fraction:
    /// `(64 × IBRD + FBRD) / 4` cycles of clk_peri (the PL011 oversamples
    /// sixteen times a divisor in sixty-fourths).
    fn period(&self, cfg: Config) -> Option<(u128, u128)> {
        let divisor = u128::from(cfg.ibrd) * 64 + u128::from(cfg.fbrd);
        let (sys, peri) = match &self.rates {
            Some(rates) => {
                let (sys, peri) = (rates.hz(Clock::SYS), rates.hz(Clock::PERI));
                (
                    (u128::from(sys.num()), u128::from(sys.den())),
                    (u128::from(peri.num()), u128::from(peri.den())),
                )
            }
            None => ((1, 1), (1, 1)),
        };
        let num = divisor * sys.0 * peri.1;
        let den = 4 * sys.1 * peri.0;
        (num != 0 && den != 0).then_some((num, den))
    }
}

/// What stands between the PL011 and its character port: the pins.
///
/// The PL011 offers every character to its port and takes every character
/// from it; this is the port it is given, and it passes each on only if the
/// mux says the signal gets that far. Called by the PL011 **with the
/// PL011's lock held**, so nothing here calls into the bank: it reads the
/// functions' lock-free masks and what the pin hooks last stored.
struct Tap {
    port: Arc<dyn CharDevice>,
    pins: Mutex<Option<Arc<Pins>>>,
    /// The QSPI bank's pins, if the board put the UART on them too.
    qspi: Mutex<Option<Arc<QspiPins>>>,
    line: Mutex<Line>,
    // What the paths taken every scheduler round and every `UARTFR` poll
    // need, as atomics: neither takes a lock of the tap's.
    /// The signals are on a bank's pins (`pins` is set).
    attached: AtomicBool,
    /// `line.frame` or `line.owed` is set.
    busy: AtomicBool,
    /// `nUARTCTS` is high: not clear to send.
    cts_high: AtomicBool,
    /// A selected RX pin is held low from outside.
    rx_low: AtomicBool,
    /// `line.rx` is set: a character is arriving.
    rx_busy: AtomicBool,
    /// No character can arrive: no pin carries RX in, or one is held low.
    rx_closed: AtomicBool,
    /// A frame began or ended and the bank has not been told.
    dirty: AtomicBool,
    /// `line.now` and `line.period` were set for the pump under way.
    begun: AtomicBool,
}

impl fmt::Debug for Tap {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Tap").finish_non_exhaustive()
    }
}

impl Tap {
    fn new(port: Arc<dyn CharDevice>) -> Tap {
        Tap {
            port,
            pins: Mutex::with_rank(LockRank::LEAF, None),
            qspi: Mutex::with_rank(LockRank::LEAF, None),
            line: Mutex::with_rank(LockRank::LEAF, Line::default()),
            attached: AtomicBool::new(false),
            busy: AtomicBool::new(false),
            cts_high: AtomicBool::new(false),
            rx_low: AtomicBool::new(false),
            rx_busy: AtomicBool::new(false),
            rx_closed: AtomicBool::new(false),
            dirty: AtomicBool::new(false),
            begun: AtomicBool::new(false),
        }
    }

    fn pins(&self) -> Option<Arc<Pins>> {
        self.pins.lock().clone()
    }

    /// Whether a QSPI-bank pad carries TX.
    fn qspi_tx(&self) -> bool {
        self.qspi.lock().as_ref().is_some_and(|q| q.tx_carried())
    }

    /// Whether a QSPI-bank pin listens for RX.
    fn qspi_rx(&self) -> bool {
        self.qspi.lock().as_ref().is_some_and(|q| q.rx_listening())
    }

    fn busy(&self) -> bool {
        self.busy.load(Ordering::Acquire)
    }

    /// Whether characters can arrive: no pins at all (the UART is wired to
    /// its port), or some pin carries RX in and nothing holds it low.
    #[inline]
    fn rx_open(&self) -> bool {
        !self.rx_closed.load(Ordering::Acquire)
    }

    /// A pump is about to run with the bank's clock at `now`. Called with
    /// no lock held.
    fn begin(&self, pins: &Pins, now: u64) {
        let cfg = self.line.lock().cfg;
        let period = pins.period(cfg);
        let mut line = self.line.lock();
        line.now = now;
        line.chain = None;
        line.period = period;
        self.begun.store(true, Ordering::Release);
    }

    /// The pump [`Tap::begin`] prepared is over.
    #[inline]
    fn end(&self) {
        self.begun.store(false, Ordering::Release);
    }

    /// Whether a pump at `tick` would have something to finish.
    fn due(&self, tick: u64) -> bool {
        let line = self.line.lock();
        line.owed || line.frame.is_some_and(|f| f.end() <= tick)
    }

    #[inline]
    fn take_dirty(&self) -> bool {
        self.dirty.load(Ordering::Acquire) && self.dirty.swap(false, Ordering::AcqRel)
    }

    /// The TX level at `tick` and when it is next worth asking.
    fn level(&self, tick: u64) -> (bool, Option<u64>) {
        let line = self.line.lock();
        let (level, next) = line.frame.map_or((true, None), |f| f.at(tick));
        (level && line.cfg.lcr_h & LCRH_BRK == 0, next)
    }

    /// Hand a character that has left the pin to the host — if a pad
    /// carries it anywhere.
    fn deliver(&self, pins: &Pins, byte: u8) -> bool {
        !(pins.tx_carried() || self.qspi_tx()) || self.port.write_byte(byte)
    }

    /// The PL011 offers the character at the head of its FIFO. `false`
    /// keeps it there: still on the wire, held by flow control, or refused
    /// by the host.
    fn transmit(&self, pins: &Pins, byte: u8) -> bool {
        let watched = pins.tx_watched();
        loop {
            let mut line = self.line.lock();
            if line.owed {
                drop(line);
                if !self.deliver(pins, byte) {
                    return false;
                }
                let mut line = self.line.lock();
                line.owed = false;
                self.busy.store(line.frame.is_some(), Ordering::Release);
                return true;
            }
            if let Some(frame) = line.frame {
                if watched && line.now < frame.end() {
                    return false;
                }
                // Its last stop bit is out — or nobody is looking any more,
                // and the rest of it is not worth an event.
                let end = frame.end().min(line.now.max(frame.start));
                line.frame = None;
                line.chain = Some(end);
                line.owed = true;
                self.dirty.store(true, Ordering::Release);
                continue;
            }
            if line.cfg.cr & CR_CTSEN != 0 && self.cts_high.load(Ordering::Acquire) {
                return false;
            }
            if !watched {
                // Nobody is watching the pin: the character is simply sent.
                drop(line);
                return self.deliver(pins, byte);
            }
            if !self.begun.load(Ordering::Acquire) {
                // A pump nobody prepared — the scheduler's, finding a
                // character that had been held back: it starts where the
                // bank stands.
                let cfg = line.cfg;
                drop(line);
                let period = pins.period(cfg);
                let mut line = self.line.lock();
                line.now = line.now.max(pins.bank.tick());
                line.period = period;
                self.begun.store(true, Ordering::Release);
                continue;
            }
            let Some((num, den)) = line.period else {
                // No bit clock to time a frame with.
                drop(line);
                return self.deliver(pins, byte);
            };
            let frame = Frame {
                pattern: line.cfg.pattern(byte),
                nbits: line.cfg.frame_bits(),
                start: line.chain.take().unwrap_or(line.now),
                num,
                den,
            };
            line.frame = Some(frame);
            self.dirty.store(true, Ordering::Release);
            self.busy.store(true, Ordering::Release);
            if frame.end() > line.now {
                return false;
            }
            // A pump that came late: the frame is already over.
        }
    }
}

impl CharDevice for Tap {
    fn read(&self, dst: &mut [u8]) -> usize {
        if !self.rx_open() {
            return 0;
        }
        self.port.read(dst)
    }

    fn write(&self, src: &[u8]) -> usize {
        src.iter().take_while(|byte| self.write_byte(**byte)).count()
    }

    fn writable(&self) -> bool {
        self.port.writable()
    }

    fn flush(&self) {
        self.port.flush();
    }

    fn input_pending(&self) -> Option<bool> {
        if !self.rx_open() {
            return Some(false);
        }
        self.port.input_pending()
    }

    fn write_byte(&self, byte: u8) -> bool {
        match self.pins() {
            Some(pins) => self.transmit(&pins, byte),
            None => self.port.write_byte(byte),
        }
    }
}

/// The interposer: whole-register accesses forwarded to the PL011's own
/// register file, with an alias write turned into a read-modify-write.
struct Interposer {
    /// The pins between the PL011 and its port.
    tap: Arc<Tap>,
    /// The PL011 itself, for the reset line to reset.
    dev: Arc<Pl011>,
    pl011: Arc<dyn MemOps>,
    /// The `RESETS` line.
    reset: ResetInput,
    /// `tx-dreq` and `rx-dreq`, at `WIRE` rank so they nest under anything.
    dreq: Mutex<[Option<WireSource>; 2]>,
}

impl fmt::Debug for Interposer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Interposer").finish_non_exhaustive()
    }
}

impl Interposer {
    fn read_word(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let mut word = [0u8; 4];
        self.pl011.read(offset, &mut word, attrs)?;
        Ok(u32::from_le_bytes(word))
    }

    /// Drive the DMA request lines from the PL011's flags. Called with no
    /// lock held; does nothing, and reads nothing, when neither is wired.
    fn refresh_dreq(&self) {
        let lines = self.dreq.lock().clone();
        if lines.iter().all(Option::is_none) {
            return;
        }
        let peek = MemAttrs::DEBUG;
        let (Ok(fr), Ok(dmacr)) = (self.read_word(UARTFR, peek), self.read_word(UARTDMACR, peek))
        else {
            return;
        };
        let levels = [
            dmacr & DMACR_TXDMAE != 0 && fr & FR_TXFF == 0,
            dmacr & DMACR_RXDMAE != 0 && fr & FR_RXFE == 0,
        ];
        for (line, level) in lines.iter().zip(levels) {
            if let Some(line) = line {
                line.set(Level::from_bool(level));
            }
        }
    }
}

impl Interposer {
    /// Copy the registers that shape the pins out of the PL011 and, if
    /// `live`, put the static levels on the mux: TX idle or breaking,
    /// `nUARTRTS`. Not live is a restore, where what the mux was last
    /// presented with is the bank's to put back. Called with no lock held.
    fn reconfigure(&self, pins: &Pins, live: bool) {
        let peek = MemAttrs::DEBUG;
        let cfg = Config {
            lcr_h: self.read_word(UARTLCR_H, peek).unwrap_or(0),
            cr: self.read_word(UARTCR, peek).unwrap_or(0),
            ibrd: self.read_word(UARTIBRD, peek).unwrap_or(0),
            fbrd: self.read_word(UARTFBRD, peek).unwrap_or(0),
        };
        let changed = {
            let mut line = self.tap.line.lock();
            let changed = line.cfg != cfg;
            line.cfg = cfg;
            changed
        };
        if !live {
            return;
        }
        // A frame on the wire is the waveform's to present.
        let tx = if self.tap.busy() { [0, 0] } else { pins.tx };
        let idle = cfg.lcr_h & LCRH_BRK == 0;
        let rts_high = cfg.cr & (CR_RTS | CR_RTSEN) == 0;
        let level = |high: bool, mask: u64| if high { mask } else { 0 };
        let main = tx[0] | pins.rts;
        let main_out = level(idle, tx[0]) | level(rts_high, pins.rts);
        let aux_out = level(idle, tx[1]);
        pins.bank.drive_function(&pins.main, main, main_out, main);
        pins.bank.drive_function(&pins.aux, tx[1], aux_out, tx[1]);
        if changed && pins.tx_watched() {
            pins.bank.wave_changed();
        }
    }

    /// Read RX and CTS off the pins. `live` says whether a change is an
    /// event — a modem interrupt, a transmitter let go, a break beginning —
    /// or only the state being put back after a restore, when what the
    /// break detector knew is in the snapshot and is not to be re-derived
    /// from pins whose drivers may not all be back. Called with no lock
    /// held.
    fn inputs(&self, pins: &Pins, live: bool) {
        let inputs = pins.bank.inputs_now();
        if live {
            let listening = pins.rx_listening();
            // Low and *held* there: a pin that merely floats on its pull is
            // an idle line, the far end being the character port.
            let low = listening != 0
                && inputs & listening == 0
                && listening & pins.bank.outside_driven() != 0;
            let now = pins.bank.tick();
            let (mut done, mut zero, mut moved) = (None, None, false);
            {
                let mut line = self.tap.line.lock();
                if let Some(frame) = &mut line.rx {
                    frame.advance(now, !low);
                    if frame.complete() {
                        done = line.rx.take();
                        moved = true;
                    }
                }
                if !low {
                    line.rx_low_since = None;
                    line.broke = false;
                    if core::mem::take(&mut line.rx_zeros) {
                        // Low for a frame's samples and not for a frame:
                        // a zero whose stop bit was missing.
                        zero = Some(line.cfg);
                    }
                } else if line.rx_low_since.is_none() {
                    line.rx_low_since = Some(now);
                }
                // A falling edge on an idle line is a start bit.
                let enabled = line.cfg.cr & CR_UARTEN != 0;
                if low && !line.rx_space && line.rx.is_none() && done.is_none() && enabled {
                    let cfg = line.cfg;
                    drop(line);
                    let period = pins.period(cfg);
                    line = self.tap.line.lock();
                    if let Some((num, den)) = period {
                        line.rx = Some(RxFrame {
                            start: now,
                            num,
                            den,
                            lcr_h: cfg.lcr_h,
                            samples: 0,
                            taken: 0,
                            level: false,
                        });
                        moved = true;
                    }
                }
                line.rx_space = low;
                self.tap.rx_busy.store(line.rx.is_some(), Ordering::Release);
            }
            if let Some(frame) = done {
                self.rx_finish(frame);
            }
            if let Some(cfg) = zero {
                self.dev
                    .receive_framed(0, true, cfg.lcr_h & LCRH_PEN != 0 && cfg.parity(0));
                self.refresh_dreq();
            }
            if moved {
                // The receiver's next instant — the middle of a stop bit,
                // the end of a break — is the bank's to wake it at.
                pins.bank.wave_changed();
            }
        }
        let low = self.tap.line.lock().rx_low_since.is_some();
        self.tap.rx_low.store(low, Ordering::Release);
        self.tap
            .rx_closed
            .store(
                low || (pins.rx_listening() == 0 && !self.tap.qspi_rx()),
                Ordering::Release,
            );
        let cts_high = inputs & pins.main.listening() & pins.cts != 0;
        if self.tap.cts_high.swap(cts_high, Ordering::AcqRel) != cts_high && live {
            self.dev.raise(INT_CTSM);
            if !cts_high {
                // Clear to send again: what was held goes out.
                self.pump(pins, pins.bank.tick());
            }
        }
    }

    /// If a frame began or ended on the TX line, tell the bank: the line's
    /// future changed. A line no frame is left on goes back to its idle
    /// level here, because a pin that has stopped being observed is not one
    /// the bank will ask about. Called with no lock held.
    fn line_changed(&self, pins: &Pins) {
        if !self.tap.take_dirty() {
            return;
        }
        if !self.tap.busy() {
            let idle = self.tap.line.lock().cfg.lcr_h & LCRH_BRK == 0;
            for (function, tx) in [(&pins.main, pins.tx[0]), (&pins.aux, pins.tx[1])] {
                pins.bank
                    .drive_function(function, tx, if idle { tx } else { 0 }, tx);
            }
        }
        pins.bank.wave_changed();
    }

    /// Pump the PL011 with the bank's clock at `now`, and tell the bank if
    /// the TX line's future changed. Called with no lock held.
    fn pump(&self, pins: &Pins, now: u64) {
        self.tap.begin(pins, now);
        self.dev.pump();
        self.tap.end();
        self.line_changed(pins);
        self.refresh_dreq();
    }

    /// A character whose samples are all in goes to the receive FIFO, with
    /// what its parity and stop bits said. Called with no lock held.
    fn rx_finish(&self, frame: RxFrame) {
        if frame.samples & 1 != 0 {
            // High in the middle of its start bit: a glitch, not a frame.
            return;
        }
        if frame.samples == 0 {
            // Not one high sample, stop bit included: a break in the
            // making, or a zero with a framing error. The line decides.
            self.tap.line.lock().rx_zeros = true;
            return;
        }
        let cfg = Config {
            lcr_h: frame.lcr_h,
            ..Config::default()
        };
        let width = 5 + ((frame.lcr_h >> 5) & 3);
        let data = (frame.samples >> 1) & ((1 << width) - 1);
        let parity = frame.lcr_h & LCRH_PEN != 0
            && ((frame.samples >> (1 + width)) & 1 != 0) != cfg.parity(data);
        let stop = (frame.samples >> frame.stop()) & 1 != 0;
        self.dev.receive_framed(data as u8, !stop, parity);
        self.refresh_dreq();
    }

    /// Whatever the RX line owes by `now`: a character whose stop bit has
    /// been sampled, a break. Called with no lock held; costs two loads
    /// when the line is idle.
    fn rx_due(&self, pins: &Pins, now: u64) {
        if self.tap.rx_busy.load(Ordering::Acquire) {
            let done = {
                let mut line = self.tap.line.lock();
                match &mut line.rx {
                    Some(frame) if frame.end() <= now => {
                        let level = frame.level;
                        frame.advance(now, level);
                        let done = line.rx.take();
                        self.tap.rx_busy.store(false, Ordering::Release);
                        done
                    }
                    _ => None,
                }
            };
            if let Some(frame) = done {
                self.rx_finish(frame);
            }
        }
        if self.tap.rx_low.load(Ordering::Acquire) {
            self.check_break(pins, now);
        }
    }

    /// The next tick the RX line needs looking at with no edge to prompt
    /// it: the middle of the stop bit of the character arriving, or the end
    /// of the frame time a low line becomes a break at.
    fn rx_deadline(&self, pins: &Pins) -> Option<u64> {
        if !self.tap.rx_busy.load(Ordering::Acquire) && !self.tap.rx_low.load(Ordering::Acquire) {
            return None;
        }
        let (cfg, frame, since, broke) = {
            let line = self.tap.line.lock();
            (line.cfg, line.rx, line.rx_low_since, line.broke)
        };
        let ends = frame.map(|f| f.end());
        let breaks = match (since, broke) {
            (Some(since), false) if cfg.cr & CR_UARTEN != 0 => {
                pins.period(cfg).map(|(num, den)| {
                    since.saturating_add((u128::from(cfg.frame_bits()) * num / den) as u64)
                })
            }
            _ => None,
        };
        match (ends, breaks) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    /// A selected RX pin held low for a whole character is a break.
    fn check_break(&self, pins: &Pins, now: u64) {
        if !self.tap.rx_low.load(Ordering::Acquire) || pins.rx_listening() == 0 {
            return;
        }
        let (cfg, since, broke) = {
            let line = self.tap.line.lock();
            (line.cfg, line.rx_low_since, line.broke)
        };
        let (Some(since), false) = (since, broke) else {
            return;
        };
        let frame = pins.period(cfg).map_or(0, |(num, den)| {
            (u128::from(cfg.frame_bits()) * num / den) as u64
        });
        if cfg.cr & CR_UARTEN != 0 && now >= since.saturating_add(frame) {
            {
                let mut line = self.tap.line.lock();
                line.broke = true;
                // The zeros it sampled on the way were this break.
                line.rx_zeros = false;
            }
            self.dev.receive_break();
            self.refresh_dreq();
        }
    }

    /// Forget the lines, for a reset of the block.
    fn reset_lines(&self) {
        {
            let mut line = self.tap.line.lock();
            let since = line.rx_low_since;
            let space = line.rx_space;
            *line = Line {
                rx_low_since: since,
                rx_space: space,
                ..Line::default()
            };
        }
        self.tap.busy.store(false, Ordering::Release);
        self.tap.rx_busy.store(false, Ordering::Release);
        if let Some(pins) = self.tap.pins() {
            self.reconfigure(&pins, true);
            if pins.tx_watched() {
                pins.bank.wave_changed();
            }
        }
    }
}

impl PinWave for Interposer {
    fn wave(&self, tick: u64, asked: u64) -> Option<u64> {
        let pins = self.tap.pins()?;
        // The receive line keeps its time on the bank's clock too: nothing
        // on a pin changes at the middle of a stop bit, and it is still the
        // instant the character exists from.
        self.rx_due(&pins, tick);
        let rx = self.rx_deadline(&pins);
        if asked & pins.tx_selected() == 0 {
            return rx;
        }
        if self.tap.due(tick) {
            // A frame ended: the host gets its character and the next one
            // in the FIFO starts where this one stopped.
            self.tap.begin(&pins, tick);
            self.dev.pump();
            self.tap.end();
            self.refresh_dreq();
        }
        let (level, next) = self.tap.level(tick);
        let _ = self.tap.take_dirty();
        let out = if level { u64::MAX } else { 0 };
        pins.bank.present(&pins.main, pins.tx[0], out, u64::MAX);
        pins.bank.present(&pins.aux, pins.tx[1], out, u64::MAX);
        match (next.filter(|_| pins.tx_watched()), rx) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }
}

impl PinClient for Interposer {
    fn inputs_changed(&self, _inputs: u64, changed: u64) {
        if let Some(pins) = self.tap.pins()
            && changed & (pins.rx[0] | pins.rx[1] | pins.cts) != 0
        {
            self.inputs(&pins, true);
        }
    }

    fn after_mux_change(&self) {
        if let Some(pins) = self.tap.pins() {
            self.inputs(&pins, true);
        }
    }
}

impl RegBlock for Interposer {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        if offset == UARTPERIPHID2 {
            return Ok(PERIPHID2_R1P5);
        }
        if !attrs.debug
            && (self.tap.rx_low.load(Ordering::Acquire)
                || self.tap.rx_busy.load(Ordering::Acquire))
            && let Some(pins) = self.tap.pins()
        {
            self.rx_due(&pins, pins.bank.now(attrs.requester.0));
        }
        let mut value = self.read_word(offset, attrs)?;
        if offset == UARTFR
            && self.tap.attached.load(Ordering::Acquire)
            && !self.tap.cts_high.load(Ordering::Acquire)
        {
            // The complement of the nUARTCTS pin.
            value |= FR_CTS;
        }
        if !attrs.debug {
            // A read of `UARTDR` may have emptied the receive FIFO.
            self.refresh_dreq();
        }
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        let value = match op {
            AliasOp::Write => wdata,
            _ => {
                if attrs.debug {
                    // The PL011 refuses a debug write; refuse before reading.
                    return Err(BusError::BadAccess);
                }
                // The read half, without side effects: see the module docs.
                let mut peek = attrs;
                peek.debug = true;
                op.apply(self.read_word(offset, peek)?, wdata)
            }
        };
        let pins = self.tap.pins();
        if let Some(pins) = &pins
            && offset == UARTDR
            && (self.tap.busy() || pins.tx_watched())
        {
            // The character enters the FIFO at the writer's own instant:
            // first whatever the line owed up to then, then the write.
            let now = pins.bank.now(attrs.requester.0);
            if self.tap.busy() {
                self.tap.begin(pins, now);
                self.dev.pump();
            }
            self.tap.begin(pins, now);
        }
        let written = self.pl011.write(offset, &value.to_le_bytes(), attrs);
        self.tap.end();
        written?;
        if let Some(pins) = &pins {
            if offset != UARTDR {
                self.reconfigure(pins, true);
            }
            self.line_changed(pins);
        }
        self.refresh_dreq();
        Ok(())
    }

    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }
}

impl Resettable for Interposer {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn line_reset(&self) {
        // The PL011's reset is its registers and FIFOs and nothing of the
        // host's: exactly what the line reaches.
        self.dev.reset(ResetKind::Cold);
        self.reset_lines();
        self.refresh_dreq();
    }
}

/// An RP2350 UART: a [`Pl011`] behind the atomic-alias bus interposer.
#[derive(Debug)]
pub struct Uart {
    pl011: Arc<Pl011>,
    interposer: Arc<Interposer>,
    region: RegionRef,
    /// The `io` property: the object whose pins the signals are on.
    io: Option<String>,
    /// The `clocks` property: the object that says what clk_peri is.
    clocks: Option<String>,
    /// The `index` property: which UART this is.
    index: u32,
    /// The `qspi` property: the QSPI bank whose pins carry it too.
    qspi: Option<String>,
}

impl Uart {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind, or is one
    /// this class does not know — the PL011's own validation.
    pub fn new(props: &Props) -> Result<Uart> {
        let mut r = props.reader();
        let port_name = r.or("port", String::from("console"))?;
        // Accepted for the PL011 inside, which only reports it to a device
        // tree nothing here publishes.
        let _ = r.or_range("clock-hz", 1u64, 1..=u64::from(u32::MAX))?;
        let io = r.optional_link("io")?.map(|l| String::from(l.as_str()));
        let clocks = r.optional_link("clocks")?.map(|l| String::from(l.as_str()));
        let index = r.or_range("index", 0u64, 0..=1)?;
        let qspi = r.optional_link("qspi")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        let port = ports::attach(props, &port_name)? as Arc<dyn CharDevice>;
        let mut uart = Uart::with_port(port, port_name)?;
        uart.io = io;
        uart.qspi = qspi;
        uart.clocks = clocks;
        uart.index = index as u32;
        Ok(uart)
    }

    /// Build one against a character device the caller already has.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if the PL011 does not expose its register block as
    /// an I/O region, which would be a change in that model.
    pub fn with_port(port: Arc<dyn CharDevice>, port_name: String) -> Result<Uart> {
        let tap = Arc::new(Tap::new(port));
        // The clock rate is only ever reported to a device tree.
        let pl011 = Pl011::with_port(Arc::clone(&tap) as Arc<dyn CharDevice>, port_name, 1);
        Uart::wrap(pl011, tap)
    }

    /// Put UART `unit`'s signals on `bank`'s pins (functions 2 and 11), with
    /// `rates` saying what clk_peri and clk_sys are. From then on the port
    /// is reached only through a muxed pin. `false` if the signals already
    /// are on a bank.
    pub fn attach(&self, bank: &Arc<PinBank>, unit: u32, rates: Option<Arc<Rates>>) -> bool {
        let pins = Arc::new(Pins {
            bank: Arc::clone(bank),
            main: bank.function(FUNCSEL_UART),
            aux: bank.function(FUNCSEL_UART_AUX),
            tx: [table::uart(unit, Signal::Tx), table::uart_aux(unit, Signal::Tx)],
            rx: [table::uart(unit, Signal::Rx), table::uart_aux(unit, Signal::Rx)],
            cts: table::uart(unit, Signal::Cts),
            rts: table::uart(unit, Signal::Rts),
            rates,
        });
        {
            let mut held = self.interposer.tap.pins.lock();
            if held.is_some() {
                return false;
            }
            *held = Some(Arc::clone(&pins));
        }
        self.interposer.tap.attached.store(true, Ordering::Release);
        bank.wave_source(Arc::downgrade(&self.interposer) as Weak<dyn PinWave>);
        bank.watch(
            Arc::downgrade(&self.interposer) as Weak<dyn PinClient>,
            pins.rx[0] | pins.rx[1] | pins.cts,
        );
        self.interposer.reconfigure(&pins, true);
        self.interposer.inputs(&pins, false);
        true
    }

    /// Put UART `unit` on the QSPI bank's pins as well (Table 679):
    /// connection only — see the module documentation. `false` if it
    /// already is.
    pub fn attach_qspi(&self, bank: &Arc<PinBank>, unit: u32) -> bool {
        let q = Arc::new(QspiPins {
            main: bank.function(FUNCSEL_UART),
            aux: bank.function(FUNCSEL_UART_AUX),
            tx: [
                table::qspi_uart(unit, Signal::Tx),
                table::qspi_uart_aux(unit, Signal::Tx),
            ],
            rx: [
                table::qspi_uart(unit, Signal::Rx),
                table::qspi_uart_aux(unit, Signal::Rx),
            ],
        });
        {
            let mut held = self.interposer.tap.qspi.lock();
            if held.is_some() {
                return false;
            }
            *held = Some(Arc::clone(&q));
        }
        // A mux or pad change there opens or closes the receiver.
        bank.watch(
            Arc::downgrade(&self.interposer) as Weak<dyn PinClient>,
            q.rx[0] | q.rx[1],
        );
        if let Some(pins) = self.interposer.tap.pins() {
            self.interposer.inputs(&pins, false);
        }
        true
    }

    /// Put the interposer in front of `pl011`, whose port is `tap`.
    fn wrap(pl011: Pl011, tap: Arc<Tap>) -> Result<Uart> {
        let ops = match pl011.region("").as_deref().map(Region::kind) {
            Some(RegionKind::Io(ops)) => Arc::clone(ops),
            _ => {
                return Err(Error::Config {
                    at: String::from(CLASS_NAME),
                    message: String::from("the PL011 has no I/O register region to wrap"),
                });
            }
        };
        let pl011 = Arc::new(pl011);
        let interposer = Arc::new(Interposer {
            tap,
            dev: Arc::clone(&pl011),
            pl011: ops,
            reset: ResetInput::new(),
            dreq: Mutex::with_rank(LockRank::WIRE, [const { None }; 2]),
        });
        let region = Arc::new(Region::io(
            "uart",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&interposer))),
        ));
        Ok(Uart {
            pl011,
            interposer,
            region,
            io: None,
            clocks: None,
            index: 0,
            qspi: None,
        })
    }

    /// The PL011 inside.
    #[must_use]
    pub fn pl011(&self) -> &Pl011 {
        &self.pl011
    }
}

impl Device for Uart {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Not the PL011's realize: all it does is publish a device-tree node.
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        self.pl011.reset(kind);
        self.interposer.reset_lines();
        self.interposer.refresh_dreq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.interposer.reset.save(w)?;
        self.pl011.save(w)?;
        let line = *self.interposer.tap.line.lock();
        let frame = line.frame.unwrap_or(Frame {
            pattern: 0,
            nbits: 0,
            start: 0,
            num: 0,
            den: 1,
        });
        w.write_bool(line.frame.is_some())?;
        w.write_u32(frame.pattern)?;
        w.write_u32(frame.nbits)?;
        w.write_u64(frame.start)?;
        for part in [frame.num, frame.den] {
            w.write_u64((part >> 64) as u64)?;
            w.write_u64(part as u64)?;
        }
        w.write_bool(line.owed)?;
        w.write_bool(line.rx_low_since.is_some())?;
        w.write_u64(line.rx_low_since.unwrap_or(0))?;
        w.write_bool(line.broke)?;
        let rx = line.rx.unwrap_or(RxFrame {
            start: 0,
            num: 0,
            den: 1,
            lcr_h: 0,
            samples: 0,
            taken: 0,
            level: false,
        });
        w.write_bool(line.rx.is_some())?;
        w.write_u64(rx.start)?;
        for part in [rx.num, rx.den] {
            w.write_u64((part >> 64) as u64)?;
            w.write_u64(part as u64)?;
        }
        w.write_u32(rx.lcr_h)?;
        w.write_u32(rx.samples)?;
        w.write_u32(rx.taken)?;
        w.write_bool(rx.level)?;
        w.write_bool(line.rx_space)?;
        w.write_bool(line.rx_zeros)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.interposer.reset.load(r)?;
        self.pl011.load(r)?;
        let framed = r.read_bool()?;
        let pattern = r.read_u32()?;
        let nbits = r.read_u32()?.min(32);
        let start = r.read_u64()?;
        let mut wide = || -> Result<u128> {
            Ok((u128::from(r.read_u64()?) << 64) | u128::from(r.read_u64()?))
        };
        let (num, den) = (wide()?, wide()?.max(1));
        let owed = r.read_bool()?;
        let low = r.read_bool()?;
        let since = r.read_u64()?;
        let broke = r.read_bool()?;
        let receiving = r.read_bool()?;
        let rx_start = r.read_u64()?;
        let mut wide = || -> Result<u128> {
            Ok((u128::from(r.read_u64()?) << 64) | u128::from(r.read_u64()?))
        };
        let (rx_num, rx_den) = (wide()?, wide()?.max(1));
        let rx = RxFrame {
            start: rx_start,
            num: rx_num,
            den: rx_den,
            lcr_h: r.read_u32()? & 0xff,
            samples: r.read_u32()?,
            taken: r.read_u32()?.min(32),
            level: r.read_bool()?,
        };
        let rx_space = r.read_bool()?;
        let rx_zeros = r.read_bool()?;
        let tap = &self.interposer.tap;
        *tap.line.lock() = Line {
            frame: framed.then_some(Frame {
                pattern,
                nbits,
                start,
                num,
                den,
            }),
            owed,
            rx_low_since: low.then_some(since),
            broke,
            rx: receiving.then_some(rx),
            rx_space,
            rx_zeros,
            ..Line::default()
        };
        tap.busy.store(framed || owed, Ordering::Release);
        tap.rx_busy.store(receiving, Ordering::Release);
        if let Some(pins) = tap.pins() {
            // Only what the registers say; the levels on the mux are in the
            // bank's snapshot.
            self.interposer.reconfigure(&pins, false);
        }
        self.interposer.refresh_dreq();
        Ok(())
    }

    fn after_load(&self) {
        // What the pins deliver is the restored bank's to say.
        if let Some(pins) = self.interposer.tap.pins() {
            self.interposer.inputs(&pins, false);
        }
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let line = match port {
            TX_DREQ_PIN => 0,
            RX_DREQ_PIN => 1,
            _ => return self.pl011.connect(port, source),
        };
        self.interposer.dreq.lock()[line] = Some(source);
        self.interposer.refresh_dreq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        match port {
            TX_DREQ_PIN | RX_DREQ_PIN => self.interposer.refresh_dreq(),
            _ => self.pl011.announce(port),
        }
    }

    fn is_runnable(&self) -> bool {
        // The receiver is filled from the host, and a refused transmission
        // retried, when the scheduler says so.
        self.pl011.is_runnable()
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.interposer, port, sources)
    }

    fn run(&self, budget: Budget) -> Consumed {
        if self.interposer.reset.held() {
            // A UART held in reset has no receiver to fill and nothing to
            // retry: what the host sent waits in the port.
            return Consumed::new(budget.ticks);
        }
        // Called every scheduler round, so nothing here takes a lock unless
        // a line needs attention.
        let tap = &self.interposer.tap;
        if (tap.rx_low.load(Ordering::Acquire) || tap.rx_busy.load(Ordering::Acquire))
            && let Some(pins) = tap.pins()
        {
            self.interposer.rx_due(&pins, pins.bank.now(0));
        }
        let consumed = self.pl011.run(budget);
        tap.end();
        if tap.dirty.load(Ordering::Acquire)
            && let Some(pins) = tap.pins()
        {
            self.interposer.line_changed(&pins);
        }
        // The host may have delivered a byte, or taken one that was held.
        self.interposer.refresh_dreq();
        consumed
    }
}

impl Instance for Uart {
    /// Resolve `io` and `clocks` to the objects they name.
    ///
    /// # Errors
    ///
    /// If `io` names something that publishes no pin bank, or `clocks`
    /// something that publishes no clock rates.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let Some(path) = &self.io else {
            return Ok(());
        };
        let bank = ctx.export_as::<PinBank>(path, PIN_BANK)?;
        let rates = match &self.clocks {
            Some(path) => Some(ctx.export_as::<Rates>(path, ExportId::CLOCK_TREE)?),
            None => None,
        };
        self.attach(&bank, self.index, rates);
        if let Some(path) = &self.qspi {
            let qspi = ctx.export_as::<PinBank>(path, PIN_BANK)?;
            self.attach_qspi(&qspi, self.index);
        }
        Ok(())
    }
}

/// The `rp.uart` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 UART: the PL011 model behind the bus interposer that gives it the atomic \
              XOR/SET/CLR aliases",
    properties: &[
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "the character port to attach to, by name (default \"console\")",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "accepted for the PL011 inside and unused: nothing here times a baud rate",
        },
        PropertySpec {
            name: "io",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 object whose pins carry the signals (default: none — the \
                      UART is wired straight to its port)",
        },
        PropertySpec {
            name: "index",
            kind: ValueKind::Uint,
            required: false,
            summary: "which UART this is, 0 (default) or 1: decides which pins are its own",
        },
        PropertySpec {
            name: "qspi",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-qspi object whose pins carry the UART as well (Table 679): \
                      connection only, no waveform",
        },
        PropertySpec {
            name: "clocks",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.clocks object whose clk_peri times the bits of an observed TX pin",
        },
    ],
    construct: |props| Ok(Box::new(Uart::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Uart::new(props)?)))
}

/// What the validator should know about `rp.uart`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("port", ValueKind::Str))
            .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
            .prop(PropSchema::new("io", ValueKind::Link))
            .prop(PropSchema::new("index", ValueKind::Uint).range(0, 1))
            .prop(PropSchema::new("qspi", ValueKind::Link))
            .prop(PropSchema::new("clocks", ValueKind::Link))
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out)
            .port(TX_DREQ_PIN, PortDir::Out)
            .port(RX_DREQ_PIN, PortDir::Out)
            .port(resetin::RESET_PIN, PortDir::In),
    ]
}

#[cfg(test)]
impl Line {
    /// `self` with the fields a snapshot does not carry taken from `other`.
    fn with_derived(self, other: &Line) -> Line {
        Line {
            now: other.now,
            chain: other.chain,
            period: other.period,
            cfg: other.cfg,
            ..self
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Level, Wire, WireId, WireIdAllocator, WireSink};
    use crate::host::chardev::CharPort;
    use alloc::string::ToString;

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    const UARTDR: u64 = 0x000;
    const UARTFR: u64 = 0x018;
    const UARTIBRD: u64 = 0x024;
    const UARTFBRD: u64 = 0x028;
    const UARTLCR_H: u64 = 0x02c;
    const UARTCR: u64 = 0x030;
    const UARTIFLS: u64 = 0x034;
    const UARTIMSC: u64 = 0x038;
    const UARTRIS: u64 = 0x03c;
    const UARTMIS: u64 = 0x040;
    const UARTICR: u64 = 0x044;
    const UARTDMACR: u64 = 0x048;

    const FR_RXFE: u32 = 1 << 4;
    const FR_TXFF: u32 = 1 << 5;
    const FR_BUSY: u32 = 1 << 3;

    fn wired() -> (Uart, Arc<CharPort>) {
        let port = Arc::new(CharPort::new());
        let uart =
            Uart::with_port(Arc::clone(&port) as Arc<dyn CharDevice>, "test".to_string()).unwrap();
        (uart, port)
    }

    fn ops(u: &Uart) -> Arc<dyn MemOps> {
        match u.region.kind() {
            RegionKind::Io(ops) => Arc::clone(ops),
            _ => unreachable!("built by Region::io"),
        }
    }

    fn peek(u: &Uart, offset: u64) -> u32 {
        let mut w = [0u8; 4];
        ops(u).read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(w)
    }

    fn poke(u: &Uart, offset: u64, value: u32) {
        ops(u)
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    /// `hw_write_masked`: one write through the XOR alias.
    fn write_masked(u: &Uart, offset: u64, values: u32, mask: u32) {
        poke(u, XOR + offset, (peek(u, offset) ^ values) & mask);
    }

    /// `uart_init(uart, 115200)` with clk_peri at 150 MHz, register for
    /// register, less the RESETS cycle.
    fn uart_init(u: &Uart) {
        // uart_set_baudrate: 8 * 150e6 / 115200 + 1 = 10417.
        poke(u, UARTIBRD, 10417 >> 7);
        poke(u, UARTFBRD, (10417 & 0x7f) >> 1);
        // uart_write_lcr_bits_masked(uart, 0, 0): UARTEN is clear, so only
        // the dummy LCR_H write that latches the divisors.
        let cr_save = peek(u, UARTCR);
        assert_eq!(cr_save & 1, 0);
        write_masked(u, UARTLCR_H, 0, 0);
        poke(u, UARTCR, cr_save);
        // 8N1 with FIFOs.
        write_masked(u, UARTLCR_H, (3 << 5) | (1 << 4), 0x7e);
        poke(u, UARTCR, 0x301);
        poke(u, UARTDMACR, 0x3);
    }

    #[test]
    fn reset_values_and_the_identification_registers() {
        let (uart, _port) = wired();
        assert_eq!(peek(&uart, UARTFR), 0x90, "TXFE | RXFE");
        assert_eq!(peek(&uart, UARTCR), 0x300, "TXE | RXE, not enabled");
        assert_eq!(peek(&uart, UARTIFLS), 0x12);
        assert_eq!(peek(&uart, UARTLCR_H), 0);
        assert_eq!(peek(&uart, UARTIMSC), 0);
        // UARTPERIPHID0-3 as the RP2350 listing gives them, then PCELLID.
        let ids: Vec<u32> = (0..8).map(|i| peek(&uart, 0xfe0 + 4 * i)).collect();
        assert_eq!(ids, [0x11, 0x10, 0x34, 0x00, 0x0d, 0xf0, 0x05, 0xb1]);
        // The same through an alias: a read is a normal read.
        assert_eq!(peek(&uart, SET + UARTPERIPHID2), 0x34);
        assert_eq!(peek(&uart, CLR + UARTCR), 0x300);
    }

    #[test]
    fn the_sdk_init_sequence_and_a_putc() {
        let (uart, port) = wired();
        uart_init(&uart);
        assert_eq!(peek(&uart, UARTIBRD), 81);
        assert_eq!(peek(&uart, UARTFBRD), 24);
        assert_eq!(peek(&uart, UARTLCR_H), 0x70);
        assert_eq!(peek(&uart, UARTCR), 0x301);
        assert_eq!(peek(&uart, UARTDMACR), 0x3);
        // uart_putc_raw: wait for !TXFF, write; uart_tx_wait_blocking: !BUSY.
        for byte in *b"Hello\r\n" {
            assert_eq!(peek(&uart, UARTFR) & FR_TXFF, 0);
            poke(&uart, UARTDR, u32::from(byte));
        }
        assert_eq!(peek(&uart, UARTFR) & FR_BUSY, 0);
        assert_eq!(port.drain(), b"Hello\r\n".to_vec());
    }

    use crate::dev::rp2::io_bank0;
    use crate::dev::rp2::pins::IoBank;
    use crate::dev::rp2::pins::testkit::{mux, probe};
    use crate::dev::rp2::pins::{PAD_IE, PAD_ISO, PAD_OD};
    use crate::dev::rp2::alias::AliasOp;

    /// UART `unit` on a bank, initialised as the SDK does it.
    fn on_pins(unit: u32) -> (Uart, Arc<CharPort>, IoBank) {
        let io = io_bank0::with_pins(30);
        let (uart, port) = wired();
        assert!(uart.attach(io.bank(), unit, None));
        assert!(!uart.attach(io.bank(), unit, None), "once");
        uart_init(&uart);
        (uart, port, io)
    }

    /// One bit at the divisor [`uart_init`] programs, with clk_peri taken
    /// as clk_sys: `(64 × 81 + 24) / 4` cycles.
    const BIT: u64 = 1302;

    #[test]
    fn a_character_reaches_the_port_only_through_a_muxed_tx_pin() {
        let (uart, port, io) = on_pins(0);
        let bank = io.bank();
        let sent = |byte: u8| {
            poke(&uart, UARTDR, u32::from(byte));
            // Shifted out either way: the FIFO does not back up.
            assert_eq!(peek(&uart, UARTFR) & (FR_BUSY | FR_TXFF), 0);
            port.drain()
        };
        // No pin selects UART0 TX.
        assert_eq!(sent(b'a'), b"");
        // gpio_set_function(0, GPIO_FUNC_UART).
        mux(bank, 0, FUNCSEL_UART);
        assert_eq!(sent(b'b'), b"b");
        assert!(bank.pin_level(0), "TX idles high");
        // GP1 is UART0's RX and GP4 is UART1's TX: neither carries it.
        mux(bank, 0, 5);
        mux(bank, 1, FUNCSEL_UART);
        mux(bank, 4, FUNCSEL_UART);
        assert_eq!(sent(b'c'), b"");
        // UART_AUX puts TX on GP2, where function 2 has CTS.
        mux(bank, 2, FUNCSEL_UART);
        assert_eq!(sent(b'd'), b"");
        mux(bank, 2, FUNCSEL_UART_AUX);
        assert_eq!(sent(b'e'), b"e");
        mux(bank, 2, 5);
        // Any of UART0's TX pins will do, and the pad has to let it out.
        mux(bank, 12, FUNCSEL_UART);
        assert_eq!(sent(b'f'), b"f");
        bank.pad_write(12, AliasOp::Set, PAD_OD);
        assert_eq!(sent(b'g'), b"");
        bank.pad_write(12, AliasOp::Xor, PAD_OD | PAD_ISO);
        assert_eq!(sent(b'h'), b"");
        bank.pad_write(12, AliasOp::Clear, PAD_ISO);
        assert_eq!(sent(b'i'), b"i");
        // UARTLCR_H.BRK holds the pin low.
        poke(&uart, SET + UARTLCR_H, 1);
        assert!(!bank.pin_level(12));
        poke(&uart, CLR + UARTLCR_H, 1);
        assert!(bank.pin_level(12));
    }

    #[test]
    fn the_qspi_banks_sd2_and_sd3_carry_uart0_with_function_11() {
        let (uart, port, _io) = on_pins(0);
        let qspi = crate::dev::rp2::io_qspi::build();
        let q = qspi.bank();
        assert!(uart.attach_qspi(q, 0));
        assert!(!uart.attach_qspi(q, 0), "once");
        let sent = |byte: u8| {
            poke(&uart, UARTDR, u32::from(byte));
            port.drain()
        };
        // At reset the QSPI pins are the QMI's.
        assert_eq!(sent(b'a'), b"");
        // What the ROM's UART bootloader selects: F11 on SD2 (TX), SD3 (RX).
        mux(q, 6, FUNCSEL_UART_AUX);
        assert_eq!(sent(b'b'), b"b");
        port.feed(b"k");
        uart.pl011().pump();
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0, "nothing listens yet");
        mux(q, 7, FUNCSEL_UART_AUX);
        uart.pl011().pump();
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'k'));
        // F2 has UART0 TX on SD0; SCLK's F11 is UART1's.
        mux(q, 6, 5);
        mux(q, 2, FUNCSEL_UART_AUX);
        assert_eq!(sent(b'c'), b"");
        mux(q, 4, FUNCSEL_UART);
        assert_eq!(sent(b'd'), b"d");
    }

    #[test]
    fn characters_arrive_only_through_a_muxed_rx_pin() {
        let (uart, port, io) = on_pins(0);
        let bank = io.bank();
        port.feed(b"xy");
        uart.pl011().pump();
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0, "RX is on no pin");
        // gpio_set_function(1, GPIO_FUNC_UART): what was sent was waiting.
        mux(bank, 1, FUNCSEL_UART);
        uart.pl011().pump();
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'x'));
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'y'));
        // With the input buffer off the pin is not listened to.
        bank.pad_write(1, AliasOp::Clear, PAD_IE);
        port.feed(b"z");
        uart.pl011().pump();
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0);
        // UART_AUX's RX on GP3.
        mux(bank, 3, FUNCSEL_UART_AUX);
        uart.pl011().pump();
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'z'));
    }

    #[test]
    fn an_rx_pin_held_low_for_a_character_is_a_break() {
        let (uart, port, io) = on_pins(0);
        let bank = io.bank();
        mux(bank, 1, FUNCSEL_UART);
        // On its pull-down with nothing outside driving it, the line is the
        // port's and idle.
        Device::advance_to(&io, 20 * BIT);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 9), 0);
        bank.set_external(1, Some(false));
        Device::advance_to(&io, 30 * BIT - 1);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 9), 0, "not a whole character yet");
        Device::advance_to(&io, 30 * BIT);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 9 | 1 << 7), 1 << 9 | 1 << 7);
        assert_eq!(peek(&uart, UARTDR), 0x500, "a zero with BE and FE");
        // One break a low, and nothing is received while it lasts.
        port.feed(b"q");
        Device::advance_to(&io, 60 * BIT);
        uart.pl011().pump();
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0);
        bank.set_external(1, Some(true));
        uart.pl011().pump();
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'q'));
    }

    /// A jumper: `from`'s level into `to`.
    fn jumper(io: &IoBank, from: &str, to: &str) -> Arc<Wire> {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let back = io.sink(to, &[id]).expect("a pin is an input");
        let wire = Wire::builder()
            .source(id)
            .sink(back.sink, back.line)
            .build_shared();
        io.connect(from, WireSource::new(Arc::clone(&wire), id))
            .expect("a pin is an output");
        wire
    }

    /// Advance the bank to `target` the way the scheduler does: stopping at
    /// each of its events on the way.
    fn run_to(io: &IoBank, target: u64) {
        while let Some(at) = Device::next_event_tick(io) {
            if at > target {
                break;
            }
            Device::advance_to(io, at);
        }
        Device::advance_to(io, target);
    }

    /// UART0 and UART1 on one bank, UART0's TX on GP0 jumpered to UART1's
    /// RX on GP5.
    fn jumpered() -> (Uart, Uart, IoBank, Arc<Wire>) {
        let io = io_bank0::with_pins(30);
        let (tx, _) = wired();
        let (rx, _) = wired();
        assert!(tx.attach(io.bank(), 0, None));
        assert!(rx.attach(io.bank(), 1, None));
        uart_init(&tx);
        uart_init(&rx);
        mux(io.bank(), 0, FUNCSEL_UART);
        mux(io.bank(), 5, FUNCSEL_UART);
        let wire = jumper(&io, "gpio0", "gpio5");
        (tx, rx, io, wire)
    }

    const UARTECR: u64 = 0x004;
    const RIS_FE: u32 = 1 << 7;
    const RIS_PE: u32 = 1 << 8;
    const RIS_BE: u32 = 1 << 9;

    #[test]
    fn a_jumpered_receiver_decodes_the_other_uarts_frames() {
        let (tx, rx, io, _wire) = jumpered();
        run_to(&io, 1000);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);
        poke(&tx, UARTDR, u32::from(b'H'));
        poke(&tx, UARTDR, u32::from(b'i'));
        // The character exists from the middle of its stop bit, on that
        // cycle: nine and a half bit times after the start bit fell.
        run_to(&io, 1000 + 9 * BIT + BIT / 2 - 1);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);
        run_to(&io, 1000 + 9 * BIT + BIT / 2);
        assert_eq!(peek(&rx, UARTFR) & FR_RXFE, 0);
        assert_eq!(peek(&rx, UARTDR), u32::from(b'H'));
        // The second follows back to back.
        run_to(&io, 1000 + 19 * BIT + BIT / 2 - 1);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);
        run_to(&io, 1000 + 19 * BIT + BIT / 2);
        assert_eq!(peek(&rx, UARTDR), u32::from(b'i'));
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_PE | RIS_BE), 0);
        run_to(&io, 1000 + 40 * BIT);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0, "and nothing else");
        assert_eq!(Device::next_event_tick(&io), None, "an idle line asks for nothing");
    }

    #[test]
    fn the_wrong_baud_rate_is_wrong_characters_and_framing_errors() {
        let (tx, rx, io, _wire) = jumpered();
        // The receiver at twice the transmitter's rate: every bit sent is
        // two bits received.
        poke(&rx, UARTIBRD, 40);
        poke(&rx, UARTFBRD, 44);
        write_masked(&rx, UARTLCR_H, 0, 0);
        run_to(&io, 1000);
        // 0x55 on the wire is 0 1010 1010 1: doubled, the receiver's first
        // frame is 0 0110 0110 and a stop bit that is low; its second
        // starts at the next falling edge and reads 0 0110 0111 and a stop.
        poke(&tx, UARTDR, 0x55);
        run_to(&io, 1000 + 20 * BIT);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_BE), RIS_FE);
        assert_eq!(peek(&rx, UARTDR), 0x100 | 0x66, "with FE");
        assert_eq!(peek(&rx, UARTDR) & 0xff, 0xe6);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);

        // A zero is nine bit times of low: eighteen of the receiver's, which
        // is longer than its whole frame — a break, once.
        poke(&rx, UARTICR, 0x7ff);
        poke(&tx, UARTDR, 0x00);
        run_to(&io, 1000 + 40 * BIT);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_BE), RIS_FE | RIS_BE);
        assert_eq!(peek(&rx, UARTDR), 0x500);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);

        // The receiver at a third of the rate: a start bit is over before
        // its middle comes, and is no start bit at all.
        poke(&rx, UARTIBRD, 244);
        poke(&rx, UARTFBRD, 8);
        write_masked(&rx, UARTLCR_H, 0, 0);
        poke(&rx, UARTICR, 0x7ff);
        poke(&tx, UARTDR, 0xff);
        run_to(&io, 1000 + 80 * BIT);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_BE), 0);
    }

    #[test]
    fn a_parity_bit_of_the_wrong_sense_is_a_parity_error() {
        let (tx, rx, io, _wire) = jumpered();
        // Even out, odd in.
        write_masked(&tx, UARTLCR_H, (3 << 5) | (1 << 4) | 0b0110, 0xfe);
        write_masked(&rx, UARTLCR_H, (3 << 5) | (1 << 4) | 0b0010, 0xfe);
        run_to(&io, 1000);
        poke(&tx, UARTDR, 0x41);
        run_to(&io, 1000 + 12 * BIT);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_PE | RIS_BE), RIS_PE);
        assert_eq!(peek(&rx, UARTDR), 0x200 | 0x41);
        // Agreeing, it is clean. (This PL011's error bits in `UARTDR` are
        // `UARTRSR`'s, which stand until `UARTECR` is written.)
        write_masked(&rx, UARTLCR_H, (3 << 5) | (1 << 4) | 0b0110, 0xfe);
        poke(&rx, UARTICR, 0x7ff);
        poke(&rx, UARTECR, 0);
        poke(&tx, UARTDR, 0x42);
        run_to(&io, 1000 + 30 * BIT);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_PE | RIS_BE), 0);
        assert_eq!(peek(&rx, UARTDR), 0x42);
    }

    #[test]
    fn a_break_sent_is_a_break_received_and_a_short_one_a_framing_error() {
        let (tx, rx, io, _wire) = jumpered();
        run_to(&io, 1000);
        // `uart_set_break(uart, true)`.
        poke(&tx, SET + UARTLCR_H, LCRH_BRK);
        run_to(&io, 1000 + 10 * BIT - 1);
        assert_eq!(peek(&rx, UARTRIS) & RIS_BE, 0, "not a whole frame yet");
        run_to(&io, 1000 + 10 * BIT);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_BE), RIS_FE | RIS_BE);
        run_to(&io, 1000 + 50 * BIT);
        assert_eq!(peek(&rx, UARTDR), 0x500);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0, "one break a low");
        poke(&tx, CLR + UARTLCR_H, LCRH_BRK);
        // And the line works again.
        poke(&rx, UARTICR, 0x7ff);
        poke(&rx, UARTECR, 0);
        poke(&tx, UARTDR, u32::from(b'k'));
        run_to(&io, 1000 + 70 * BIT);
        assert_eq!(peek(&rx, UARTDR), u32::from(b'k'));

        // Low past the stop bit's middle and high before the frame's end:
        // a zero that had no stop bit.
        let start = 1000 + 100 * BIT;
        run_to(&io, start);
        poke(&tx, SET + UARTLCR_H, LCRH_BRK);
        run_to(&io, start + 9 * BIT + 3 * BIT / 4);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);
        poke(&tx, CLR + UARTLCR_H, LCRH_BRK);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_BE), RIS_FE);
        assert_eq!(peek(&rx, UARTDR), 0x100);
    }

    #[test]
    fn a_snapshot_resumes_a_character_half_received() {
        let (tx, rx, io, _wire) = jumpered();
        run_to(&io, 1000);
        poke(&tx, UARTDR, 0xa5);
        run_to(&io, 1000 + 4 * BIT);
        let line = *rx.interposer.tap.line.lock();
        let frame = line.rx.expect("a character is arriving");
        // The edge at four bit times took the four samples before it.
        assert_eq!((frame.start, frame.taken), (1000, 4));

        let (restored, _) = wired();
        crate::dev::rp2::round_trip(&rx, &restored);
        let got = *restored.interposer.tap.line.lock();
        assert_eq!(got.rx, line.rx);
        assert_eq!((got.rx_space, got.rx_zeros), (line.rx_space, line.rx_zeros));
        assert!(restored.interposer.tap.rx_busy.load(Ordering::Acquire));
        // The original finishes it.
        run_to(&io, 1000 + 10 * BIT);
        assert_eq!(peek(&rx, UARTDR), 0xa5);
    }

    #[test]
    fn cts_holds_the_transmitter_and_rts_is_on_its_pin() {
        let (uart, port, io) = on_pins(0);
        let bank = io.bank();
        mux(bank, 0, FUNCSEL_UART);
        // No pin selects nUARTCTS: the OR of nothing is low, which is clear
        // to send.
        assert_eq!(peek(&uart, UARTFR) & 1, 1);
        mux(bank, 2, FUNCSEL_UART);
        assert_eq!(peek(&uart, UARTFR) & 1, 1, "on its pull-down");
        bank.set_external(2, Some(true));
        assert_eq!(peek(&uart, UARTFR) & 1, 0);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 1), 1 << 1, "CTSMRIS");
        poke(&uart, UARTICR, 1 << 1);
        // Without CTSEN the pin is only reported.
        poke(&uart, UARTDR, u32::from(b'a'));
        assert_eq!(port.drain(), b"a");
        poke(&uart, SET + UARTCR, 1 << 15);
        poke(&uart, UARTDR, u32::from(b'b'));
        assert_eq!(port.drain(), b"");
        assert_ne!(peek(&uart, UARTFR) & FR_BUSY, 0, "held in the FIFO");
        bank.set_external(2, Some(false));
        assert_eq!(port.drain(), b"b");
        assert_eq!(peek(&uart, UARTRIS) & (1 << 1), 1 << 1);
        // nUARTRTS: high until UARTCR.RTS asserts it.
        mux(bank, 3, FUNCSEL_UART);
        assert!(bank.pin_level(3));
        poke(&uart, SET + UARTCR, 1 << 11);
        assert!(!bank.pin_level(3));
    }

    #[test]
    fn a_frame_is_its_bits_in_wire_order() {
        let n81 = Config {
            lcr_h: 3 << 5,
            ..Config::default()
        };
        assert_eq!(n81.frame_bits(), 10);
        // Start, 0x55 LSB first, stop.
        assert_eq!(n81.pattern(0x55) & 0x3ff, 1 << 9 | 0x55 << 1);
        // 7 bits, even parity, two stops: 0x41 has two ones.
        let e72 = Config {
            lcr_h: (2 << 5) | LCRH_PEN | LCRH_EPS | LCRH_STP2,
            ..Config::default()
        };
        assert_eq!(e72.frame_bits(), 11);
        assert_eq!(e72.pattern(0xc1) & 0x7ff, 0b11 << 9 | 0x41 << 1);
        let odd = Config {
            lcr_h: (3 << 5) | LCRH_PEN,
            ..Config::default()
        };
        assert_eq!(odd.pattern(0x03) & 0x7ff, 1 << 10 | 1 << 9 | 0x03 << 1);
        let stick = Config {
            lcr_h: (3 << 5) | LCRH_PEN | LCRH_EPS | LCRH_SPS,
            ..Config::default()
        };
        assert_eq!(stick.pattern(0xff) & 0x7ff, 1 << 10 | 0xff << 1);
    }

    /// The levels `pin` shows over the ten bit times from `start`, sampled
    /// one cycle before and on each bit boundary.
    fn bits(io: &IoBank, pin: &crate::dev::rp2::pins::testkit::Probe, start: u64) -> u32 {
        let mut seen = 0;
        for k in 0..10 {
            Device::advance_to(io, start + k * BIT);
            let level = pin.high();
            Device::advance_to(io, start + (k + 1) * BIT - 1);
            assert_eq!(pin.high(), level, "bit {k} holds for its whole time");
            seen |= u32::from(level) << k;
        }
        seen
    }

    #[test]
    fn an_observed_tx_pin_carries_the_waveform_and_the_fifo_keeps_time() {
        let (uart, port, io) = on_pins(0);
        let bank = io.bank();
        mux(bank, 0, FUNCSEL_UART);
        // Unobserved, a character is simply sent.
        poke(&uart, UARTDR, 0x41);
        assert_eq!(port.drain(), [0x41]);
        assert_eq!(Device::next_event_tick(&io), None);

        // A wire on the pin: from here on it is a shift register.
        let pin = probe(&io, "gpio0");
        assert!(pin.high());
        Device::advance_to(&io, 1000);
        poke(&uart, UARTDR, 0x55);
        poke(&uart, UARTDR, 0xa3);
        assert!(!pin.high(), "the start bit, at the write");
        assert_ne!(peek(&uart, UARTFR) & FR_BUSY, 0);
        assert_eq!(port.drain(), b"", "not until its stop bit");
        assert_eq!(bits(&io, &pin, 1000), 1 << 9 | 0x55 << 1);
        assert_eq!(port.drain(), b"");
        // The second follows the first's stop bit exactly, and the port is
        // given the first there.
        assert_eq!(bits(&io, &pin, 1000 + 10 * BIT), 1 << 9 | 0xa3 << 1);
        assert_eq!(port.drain(), [0x55]);
        assert_ne!(peek(&uart, UARTFR) & FR_BUSY, 0);
        Device::advance_to(&io, 1000 + 20 * BIT);
        assert_eq!(port.drain(), [0xa3]);
        assert_eq!(peek(&uart, UARTFR) & FR_BUSY, 0);
        assert!(pin.high());
        assert_eq!(Device::next_event_tick(&io), None, "idle again");

        // Half the rate, even parity and two stop bits: twelve bits of two.
        poke(&uart, UARTIBRD, 162);
        poke(&uart, UARTFBRD, 48);
        write_masked(&uart, UARTLCR_H, (3 << 5) | (1 << 4) | 0b1110, 0xfe);
        let start = 1000 + 30 * BIT;
        Device::advance_to(&io, start);
        poke(&uart, UARTDR, 0x0f);
        let mut seen = 0u32;
        for k in 0..12 {
            Device::advance_to(&io, start + k * 2 * BIT + BIT);
            seen |= u32::from(pin.high()) << k;
        }
        // Start, 0x0f, a parity bit of zero, two stops.
        assert_eq!(seen, 0b11 << 10 | 0x0f << 1);
        Device::advance_to(&io, start + 24 * BIT - 1);
        assert_eq!(port.drain(), b"");
        Device::advance_to(&io, start + 24 * BIT);
        assert_eq!(port.drain(), [0x0f]);

        // Muxed away mid-frame, the rest of the character goes nowhere, and
        // the line is idle again by the time a pin selects it.
        poke(&uart, UARTDR, 0x00);
        assert!(!pin.high());
        mux(bank, 0, 5);
        poke(&uart, UARTDR, 0x41);
        assert_eq!(peek(&uart, UARTFR) & FR_BUSY, 0);
        assert_eq!(port.drain(), b"");
        mux(bank, 0, FUNCSEL_UART);
        assert!(pin.high());
        assert_eq!(Device::next_event_tick(&io), None);
    }

    #[test]
    fn a_snapshot_resumes_a_frame_on_the_wire() {
        let build = || {
            let (uart, port, io) = on_pins(0);
            mux(io.bank(), 0, FUNCSEL_UART);
            let pin = probe(&io, "gpio0");
            (uart, port, io, pin)
        };
        let (saved, _port, saved_io, _pin) = build();
        Device::advance_to(&saved_io, 500);
        poke(&saved, UARTDR, 0x5a);
        poke(&saved, UARTDR, 0x33);
        Device::advance_to(&saved_io, 500 + 3 * BIT);

        let (restored, port, io, pin) = build();
        crate::dev::rp2::round_trip(&saved_io, &io);
        crate::dev::rp2::round_trip(&saved, &restored);
        Device::after_load(&io);
        Device::after_load(&restored);
        // All but what is derived, which the next pump works out again.
        let before = *saved.interposer.tap.line.lock();
        let after = *restored.interposer.tap.line.lock();
        assert_eq!(before, after.with_derived(&before));
        assert!(after.frame.is_some());
        assert_eq!(Device::next_event_tick(&io), Device::next_event_tick(&saved_io));
        // The rest of the first frame, then the second, bit for bit.
        let rest = (3..10).fold(0u32, |seen, k| {
            Device::advance_to(&io, 500 + k * BIT);
            seen | u32::from(pin.high()) << k
        });
        assert_eq!(rest, (1 << 9 | 0x5a << 1) & !0b111);
        assert_eq!(bits(&io, &pin, 500 + 10 * BIT), 1 << 9 | 0x33 << 1);
        Device::advance_to(&io, 500 + 20 * BIT);
        assert_eq!(port.drain(), [0x5a, 0x33]);
    }

    #[test]
    fn alias_writes_set_clear_and_toggle_control_bits() {
        let (uart, _port) = wired();
        // hw_set_bits(&uart->cr, UARTEN)
        poke(&uart, SET + UARTCR, 0x1);
        assert_eq!(peek(&uart, UARTCR), 0x301);
        // uart_disable_before_lcr_write: hw_clear_bits(cr, UARTEN|TXE|RXE)
        poke(&uart, CLR + UARTCR, 0x301);
        assert_eq!(peek(&uart, UARTCR), 0);
        poke(&uart, XOR + UARTCR, 0x101);
        assert_eq!(peek(&uart, UARTCR), 0x101);
        // uart_set_irqs_enabled: RXIM | RTIM, then the RX trigger level.
        poke(&uart, SET + UARTIMSC, (1 << 4) | (1 << 6));
        assert_eq!(peek(&uart, UARTIMSC), 0x50);
        write_masked(&uart, UARTIFLS, 0, 0x38);
        assert_eq!(peek(&uart, UARTIFLS), 0x02);
        poke(&uart, CLR + UARTIMSC, 1 << 6);
        assert_eq!(peek(&uart, UARTIMSC), 0x10);
        // A halfword through the SET alias is replicated, then masked by
        // the register's own width.
        ops(&uart)
            .write(SET + UARTDMACR, &[0x04, 0x00], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(peek(&uart, UARTDMACR), 0x4);
    }

    #[test]
    fn an_alias_access_to_the_data_register_does_not_pop_the_receive_fifo() {
        let (uart, port) = wired();
        uart_init(&uart);
        port.feed(b"xy");
        uart.pl011().pump();
        assert_eq!(peek(&uart, UARTFR) & FR_RXFE, 0);
        // The interposer reads UARTDR before it writes it. That read peeks.
        poke(&uart, SET + UARTDR, 0);
        poke(&uart, CLR + UARTDR, 0xff);
        // Both bytes are still there, in order.
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'x'));
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'y'));
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0);
        // And what the two alias writes transmitted is the modified peek.
        assert_eq!(port.drain(), [b'x', 0]);
    }

    #[test]
    fn a_debug_access_has_no_side_effect() {
        let (uart, port) = wired();
        uart_init(&uart);
        port.feed(b"z");
        uart.pl011().pump();
        let mut w = [0u8; 4];
        ops(&uart).read(UARTDR, &mut w, MemAttrs::DEBUG).unwrap();
        assert_eq!(w[0], b'z');
        assert_eq!(peek(&uart, UARTFR) & FR_RXFE, 0, "still there");
        for alias in [0, SET] {
            assert_eq!(
                ops(&uart).write(alias + UARTCR, &[0; 4], MemAttrs::DEBUG),
                Err(BusError::BadAccess)
            );
        }
        assert_eq!(peek(&uart, UARTCR), 0x301);
    }

    #[derive(Debug, Default)]
    struct Probe {
        level: AtomicU32,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level
                .store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    #[test]
    fn interrupt_driven_receive_as_the_sdk_does_it() {
        let (uart, port) = wired();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        uart.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
        let high = || probe.level.load(Ordering::Relaxed) != 0;

        uart_init(&uart);
        // uart_set_irqs_enabled(uart, true, false)
        poke(&uart, UARTIMSC, (1 << 4) | (1 << 6));
        write_masked(&uart, UARTIFLS, 0, 0x38);
        assert!(!high());
        port.feed(b"ok");
        uart.pl011().pump();
        assert!(high(), "the receive timeout says there is data");
        assert_ne!(peek(&uart, UARTMIS) & (1 << 6), 0);
        // The handler: while (uart_is_readable) uart_getc.
        let mut got = Vec::new();
        while peek(&uart, UARTFR) & FR_RXFE == 0 {
            got.push(peek(&uart, UARTDR) as u8);
        }
        assert_eq!(got, b"ok");
        assert!(!high(), "draining the FIFO is the acknowledgement");
        // UARTICR through the SET alias clears what it is given.
        poke(&uart, SET + UARTICR, 0x7ff);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 10), 0);
    }

    #[test]
    fn the_dma_requests_follow_the_enables_and_the_fifos() {
        use crate::dev::rp2::tickin::probe::watch;

        let (uart, port) = wired();
        let (_wt, tx) = watch(&uart, TX_DREQ_PIN);
        let (_wr, rx) = watch(&uart, RX_DREQ_PIN);
        assert!(!tx.is_high() && !rx.is_high(), "UARTDMACR resets to zero");
        // `uart_init` sets both enables: there is room to transmit and
        // nothing to receive.
        uart_init(&uart);
        assert!(tx.is_high() && !rx.is_high());
        // A byte from the host arrives when the scheduler runs the UART.
        port.feed(b"hi");
        Device::run(&uart, Budget::of(1));
        assert!(rx.is_high());
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'h'));
        assert!(rx.is_high(), "one left");
        // A debugger's read takes nothing and moves nothing.
        let mut w = [0u8; 4];
        ops(&uart).read(UARTDR, &mut w, MemAttrs::DEBUG).unwrap();
        assert!(rx.is_high());
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'i'));
        assert!(!rx.is_high(), "the read that emptied the FIFO dropped it");
        // `hw_clear_bits(&uart_hw->dmacr, TXDMAE)`.
        poke(&uart, CLR + UARTDMACR, 0x2);
        assert!(!tx.is_high());
        poke(&uart, SET + UARTDMACR, 0x2);
        assert!(tx.is_high());
        Device::reset(&uart, ResetKind::Cold);
        assert!(!tx.is_high() && !rx.is_high());
        let schema = &schemas()[0];
        assert_eq!(
            schema.port_named(TX_DREQ_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
        assert_eq!(
            schema.port_named(RX_DREQ_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let (saved, port) = wired();
        uart_init(&saved);
        poke(&saved, SET + UARTIMSC, 1 << 4);
        port.feed(b"abc");
        saved.pl011().pump();
        let (restored, _other) = wired();
        crate::dev::rp2::round_trip(&saved, &restored);
        for offset in [
            UARTFR, UARTIBRD, UARTFBRD, UARTLCR_H, UARTCR, UARTIFLS, UARTIMSC, UARTRIS, UARTDMACR,
        ] {
            assert_eq!(
                peek(&saved, offset),
                peek(&restored, offset),
                "{offset:#x}"
            );
        }
        assert_eq!(peek(&restored, UARTIBRD), 81);
        for byte in *b"abc" {
            assert_eq!(peek(&restored, UARTDR) & 0xff, u32::from(byte));
        }
        Device::reset(&restored, ResetKind::Cold);
        assert_eq!(peek(&restored, UARTCR), 0x300);
        assert_eq!(peek(&restored, UARTIBRD), 0);
    }

    #[test]
    fn the_resets_line_is_the_pl011s_reset_and_holds_the_receiver_off() {
        use crate::dev::rp2::resetin::testkit as line;
        use crate::dev::rp2::tickin::probe::watch;

        let (uart, port) = wired();
        let (_wi, irq) = watch(&uart, IRQ_PIN);
        let (_wt, tx) = watch(&uart, TX_DREQ_PIN);
        let pin = line::released(&uart);
        uart_init(&uart);
        // RXIM | RTIM, as `uart_set_irqs_enabled` sets them.
        poke(&uart, SET + UARTIMSC, (1 << 4) | (1 << 6));
        port.feed(b"abc");
        Device::run(&uart, Budget::of(1));
        assert!(irq.is_high() && tx.is_high());

        // `reset_block(RESET_UART1)`.
        line::set(&pin, true);
        assert!(!irq.is_high() && !tx.is_high(), "its outputs drop");
        assert_eq!(peek(&uart, UARTCR), 0, "a held block reads zero");
        assert_eq!(peek(&uart, UARTPERIPHID2), 0, "all of it");
        poke(&uart, UARTIBRD, 99);
        poke(&uart, UARTDR, u32::from(b'!'));
        // The host's bytes wait in the port: there is no receiver.
        port.feed(b"de");
        Device::run(&uart, Budget::of(1));
        assert_eq!(port.pending_input(), 2);
        assert_eq!(port.drain(), b"".to_vec(), "and nothing was sent");

        // `unreset_block_wait`.
        line::set(&pin, false);
        for (offset, reset) in [
            (UARTFR, 0x90),
            (UARTIBRD, 0),
            (UARTFBRD, 0),
            (UARTLCR_H, 0),
            (UARTCR, 0x300),
            (UARTIFLS, 0x12),
            (UARTIMSC, 0),
            // The PL011 model's level-triggered TXRIS: an empty FIFO.
            (UARTRIS, 0x20),
            (UARTMIS, 0),
            (UARTDMACR, 0),
        ] {
            assert_eq!(peek(&uart, offset), reset, "reset of {offset:#x}");
        }
        // The port survived, and the UART works again.
        uart_init(&uart);
        poke(&uart, UARTDR, u32::from(b'k'));
        assert_eq!(port.drain(), b"k".to_vec());
        Device::run(&uart, Budget::of(1));
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'd'));
    }
}
