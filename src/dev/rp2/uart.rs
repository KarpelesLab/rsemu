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
//! * **TX.** A character is offered to the port, at its last stop bit, only
//!   if some pin selects this UART's TX and its pad passes the signal on —
//!   not isolated, output not disabled, no override in the way
//!   ([`PinFunction::carried`]). With no such pin the character is shifted
//!   out into nothing: it takes its frame time, `TXFF` and `BUSY` behave as
//!   ever and the port sees no byte. Firmware that forgets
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
//!   while the pin is high. `nUARTRTS` is driven low for `UARTCR.RTS`, or
//!   with `RTSEN` while the receive FIFO is below its `RXIFLSEL` level
//!   (§12.1.4.1) — and the host's end of the line honours it, finishing the
//!   character it is sending and starting no other until the FIFO drains
//!   below the level again.
//!
//! **The TX waveform, when somebody is watching.** The transmitter keeps
//!   time whether or not anybody looks (below, "Time"), and a TX pin nobody
//!   watches costs nothing: a read of `GPIO_IN` or the pin's `STATUS` asks
//!   for the frame's level at the instant of the read, and `INTR`'s raw edge
//!   bits have every edge a frame made ([`pins`](super::pins),
//!   "Waveforms"). While a
//!   TX pin is *observed* — a wire on it (a jumper to another pin), an
//!   enabled GPIO interrupt, a PIO state machine that samples it; see
//!   [`pins`](super::pins), "Waveforms" — the frame in the shift register is
//!   on that pin: start bit, `WLEN` data bits LSB first, parity as
//!   `PEN`/`EPS`/`SPS` say, one or two stop bits, each bit its bit time,
//!   frames back to back while the FIFO supplies them, and every edge an
//!   event of the bank's on its own clk_sys cycle. That is exact enough for
//!   pico-examples' `uart_rx.pio` or a GPIO-interrupt receiver on a
//!   jumpered pin to decode.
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
//! # Time
//!
//! **One tick of this device's clock domain is one cycle of clk_sys**, the
//! pins' clock too; `clocks` names the `rp.clocks` whose clk_peri and
//! clk_sys rates turn the baud divisor into ticks (without it the two are
//! taken as equal). The PL011 inside is put in its *timed* mode
//! ([`Pl011::set_timed`]) and this class is its transmitter:
//!
//! * **A character takes its frame time** — `1 + WLEN + PEN + STP2 + 1`
//!   bits of `(64 × IBRD + FBRD) / 4` cycles of clk_peri each, the PL011's
//!   sixteen-times oversampling of a divisor in sixty-fourths (TRM §2.4.3)
//!   — from the instant of the write that queued it, or the end of the
//!   frame before it. A character leaves the FIFO for the shift register as
//!   its frame starts, so the FIFO holds 32 (§12.1.2: "two 32-byte
//!   FIFOs") besides the one on the wire; `TXFE` is the FIFO empty, `BUSY` the FIFO or the shift register
//!   busy (TRM §3.3.3), `TXFF` the FIFO full, and the host is given each
//!   character at its last stop bit. A `UARTLCR_H`, divisor or clock change
//!   shapes the frames that start after it. With no divisor programmed
//!   there is no bit clock and a character goes at once.
//! * **`UARTEN` and `TXE`** gate the shift register: cleared "in the middle
//!   of transmission or reception, it completes the current character
//!   before stopping" (TRM §3.3.8), and the FIFO waits for them. **`UARTEN`
//!   and `RXE`** gate the receiver the same way — a character from the host
//!   is taken only while both are set, one arriving on the RX pin only if
//!   its start bit found them set. `nUARTCTS` is checked before each
//!   character with `CTSEN` (§12.1.4.2).
//! * **The transmit interrupt is a transition** (§12.1.6.3, "based on a
//!   transition through a level, rather than on the level itself"): `TXRIS`
//!   sets when a character leaving the FIFO takes it to its trigger level
//!   (with the FIFOs off, when the holding register empties), and clears
//!   when writes take it above again or through `UARTICR`. An idle UART
//!   whose `TXIM` is enabled is not interrupted.
//! * **The receive interrupt is latched** too (§12.1.6.2): `RXRIS` sets
//!   when a character enters the FIFO at or above the `RXIFLSEL` level —
//!   1/8, 1/4, 1/2, 3/4 or 7/8 of 32 — and clears when reads take the FIFO
//!   below it or through `UARTICR` (the PL011's module docs say what is
//!   inferred).
//! * **The receive timeout** (§12.1.6.4) asserts after 32 bit periods with
//!   nothing received and the receive FIFO not empty, and clears when the
//!   FIFO is read empty or through `UARTICR`. Its instant is an event when
//!   `RTIM` is set, and is worked out at the next read otherwise.
//! * **Loopback** (`LBE`) puts each character into this UART's own receive
//!   FIFO at its last stop bit, and nothing leaves the chip.
//!
//! The block is lazily advanced: a register access is answered **where the
//! accessing processor stands** ([`LazyHandle::reader_tick`]), so a poll of
//! `BUSY` sees the last stop bit go on its own cycle, and the end of the
//! frame in the shift register is the block's next event — one per
//! character while it transmits, none while it is idle. `UARTFR` is
//! *steady* between those events ([`MemOps::steady_read`]): a processor
//! spinning on `TXFF` or `BUSY`, as pico-sdk's `uart_putc` and
//! `uart_tx_wait_blocking` do, is skipped to the end of the frame by
//! [`core::idle`](crate::core::idle) rather than interpreted for it.
//!
//! # The host's end of the line
//!
//! The character port is a terminal on the far end of a wire at the UART's
//! own rate, and it keeps that wire's time in both directions.
//!
//! **Receiving.** The host sends one character a frame: the first waiting
//! character starts its start bit where the scheduler next catches the
//! block up after the host sent it (a round's close), and while the port
//! has more each starts at the end of the last stop bit before it, back to
//! back. A character enters the receive FIFO at the middle of its first
//! stop bit, as one decoded off the RX pin does, on its own cycle — the
//! block's next event, one per character while the host is sending and none
//! otherwise. So firmware's FIFO fills at line rate, `RXRIS` and the
//! receive timeout come when they would, and firmware that reads too
//! slowly loses characters to an **overrun** — `UARTDR.OE`, `OERIS`, the
//! character dropped and the FIFO's 32 kept (§12.1.8) — as it would on a
//! real line. The frame has the shape and bit time `UARTLCR_H`, `IBRD`,
//! `FBRD` and clk_peri give it when it starts; the host is taken to send
//! in that format, so it is always received intact. A character starts
//! only while the receiver would hear it — `UARTEN` and `RXE` set, a pin
//! listening for RX, not in loopback, not held in reset — and once started
//! it completes, like one on the pin. With no divisor programmed there is
//! no bit clock to pace by, and what the host sent arrives at once.
//!
//! **Transmitting.** A real line has no back pressure: the frame ends on
//! its cycle whether or not anybody at the far end is listening. The
//! transmitter here keeps exactly that time, so `BUSY`, `TXFF`, `TXFE`,
//! the transmit interrupt and the DMA request are the part's whatever the
//! host does. A character the port will not take when its stop bit goes —
//! a terminal nobody drains — is not lost either: it waits in a backlog on
//! the host's side (up to a mebibyte of characters, beyond the
//! port's own queue) and is offered again at every scheduler call. Neither
//! is guest state, as the port's queue is not. Only a host that has
//! refused more than that holds the shift register, `BUSY` set, until it
//! takes one — the choice between stalling the guest and dropping its
//! output, made for not dropping it, at a point no interactive or test
//! console reaches.
//!
//! # What is not modelled
//!
//! * A host that sends in a format the UART is not set to: host characters
//!   are always well framed, so they never raise `FE`, `PE` or `BE`.
//! * The DMA burst requests (`UARTRXDMABREQ`, `UARTTXDMABREQ`): each line
//!   is the single request.
//! * IrDA, and the modem lines but CTS and RTS.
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
//! receiver to exist again. A character in the shift register goes with
//! the FIFOs. The character port itself is the host's and is
//! not touched.
//!
//! # DMA requests
//!
//! The PL011 model stores `UARTDMACR` and does nothing with it, so the two
//! request lines are made here, from what the PL011 already reports:
//!
//! * `tx-dreq` — `UARTCR.UARTEN`, `UARTDMACR.TXDMAE` and the transmit FIFO
//!   not full (`UARTFR.TXFF` clear): it rises as each frame takes a
//!   character from the FIFO;
//! * `rx-dreq` — `UARTCR.UARTEN`, `UARTDMACR.RXDMAE` and the receive FIFO
//!   not empty (`UARTFR.RXFE` clear), and with `UARTDMACR.DMAONERR` set,
//!   no error interrupt asserted: the request is "masked out when the UART
//!   error interrupt, UARTEINTR, is asserted" and stays so "until the
//!   UARTEINTR is cleared" (§12.1.5). `UARTEINTR` is the OR of the four
//!   error sources after `UARTIMSC`, as every individual interrupt output
//!   is a masked source (§12.1.6.6); the transmit request is unaffected.
//!
//! "All request signals are de-asserted if the UART is disabled or the
//! relevant DMA enable bit ... is cleared" (§12.1.5).
//!
//! Both are levels in the sense [`dma`](super::dma) defines — high means one
//! more transfer is good now — and are recomputed after every register
//! access and every event of the block's, so a DMA write that fills the FIFO
//! drops `tx-dreq` inside that write and the frame that makes room raises it
//! on its own cycle. They go to `dreq28`/`dreq29` (UART0) and
//! `dreq30`/`dreq31` (UART1). Each is the *single* request
//! (`UARTRXDMASREQ`, `UARTTXDMASREQ`), which is what a channel paced one
//! transfer per request reads; the burst requests at the watermarks are not
//! made. A line nobody wired costs nothing.
//!
//! Sources: the RP2350 datasheet §2.1.3 and §12.1 (which reproduces the
//! PL011 TRM's operation and interrupt descriptions); ARM DDI 0183, the
//! PL011 TRM, §2.4 and §3.3; pico-sdk `hardware_uart/uart.c` (BSD-3-Clause)
//! for what firmware does with the block. The PL011 itself is
//! `dev::arm::pl011`. No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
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
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemOps, MemResult, Region, RegionKind, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::arm::pl011::{FIFO_DEPTH_R1P5, Pl011};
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
/// 5: the transmitter keeps time whether or not its pin is watched: the
/// shift register's character, a character the host has not taken, when
/// the shift register went free and the clocks its frames run on, the
/// receive timeout's deadline, and the block's tick.
/// 6: the character the host is sending, and when its end of the line is
/// free again.
const STATE_VERSION: u32 = 6;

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
/// `UARTCR` and the bits the line cares about.
const UARTCR: u64 = 0x030;
const CR_UARTEN: u32 = 1 << 0;
const CR_LBE: u32 = 1 << 7;
const CR_TXE: u32 = 1 << 8;
const CR_RXE: u32 = 1 << 9;
const CR_RTS: u32 = 1 << 11;
const CR_RTSEN: u32 = 1 << 14;
const CR_CTSEN: u32 = 1 << 15;
/// `UARTIMSC`, and its receive-timeout bit.
const UARTIMSC: u64 = 0x038;
const INT_RT: u32 = 1 << 6;
/// `CTSMRIS`: the nUARTCTS modem interrupt.
const INT_CTSM: u32 = 1 << 1;
/// `UARTDMACR` and its two enables.
const UARTDMACR: u64 = 0x048;
const DMACR_RXDMAE: u32 = 1 << 0;
const DMACR_TXDMAE: u32 = 1 << 1;
const DMACR_DMAONERR: u32 = 1 << 2;
/// `UARTRIS`/`UARTMIS`: the four error interrupts — framing, parity, break
/// and overrun — whose OR is `UARTEINTR` (§12.1.6.5).
const INT_ERRORS: u32 = 0xf << 7;
/// `UARTMIS`.
const UARTMIS: u64 = 0x040;

/// `UARTPERIPHID2`.
const UARTPERIPHID2: u64 = 0xfe8;
/// What it reads on an RP2350: revision 3 (r1p5), designer nibble 4.
const PERIPHID2_R1P5: u32 = 0x34;

/// "No event".
const NEVER: u64 = u64::MAX;

/// The receive timeout: "no more data is received during a 32-bit period"
/// (§12.1.6.4), in bit times.
const RT_BITS: u128 = 32;

/// How many characters the host may owe the port before the transmitter
/// waits for it: see the module documentation, "The host's end of the
/// line". On top of the port's own queue.
const BACKLOG: usize = 1 << 20;

/// One character from the host on its way in: the host's end of the line
/// sends it at this UART's own bit rate, and the receiver has it at the
/// middle of its stop bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct HostFrame {
    byte: u8,
    /// The tick its start bit falls on.
    start: u64,
    /// A bit lasts `num / den` ticks.
    num: u128,
    den: u128,
    /// `UARTLCR_H` as the frame began: its shape.
    lcr_h: u32,
}

impl HostFrame {
    fn cfg(&self) -> Config {
        Config {
            lcr_h: self.lcr_h,
            ..Config::default()
        }
    }

    /// The tick `halves` half bits after the start bit falls.
    fn half(&self, halves: u32) -> u64 {
        self.start
            .saturating_add((u128::from(halves) * self.num / (2 * self.den)) as u64)
    }

    /// The middle of the first stop bit: where the receiver has the
    /// character, as it has one decoded off the pin ([`RxFrame::end`]).
    fn arrives(&self) -> u64 {
        let stop = 1 + 5 + ((self.lcr_h >> 5) & 3) + u32::from(self.lcr_h & LCRH_PEN != 0);
        self.half(2 * stop + 1)
    }

    /// The end of the last stop bit: where the next character can start.
    fn end(&self) -> u64 {
        self.half(2 * self.cfg().frame_bits())
    }
}

/// One character in the transmit shift register: the byte, its bits in wire
/// order — start, data LSB first, parity, stop — and when each begins.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Frame {
    byte: u8,
    pattern: u32,
    nbits: u32,
    /// The tick the start bit falls on.
    start: u64,
    /// A bit lasts `num / den` ticks.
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

/// The registers that shape the line, as last written.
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

    /// Whether the shift register may take the next character: the UART and
    /// its transmit section enabled (TRM §3.3.8: either cleared "in the
    /// middle of transmission ... completes the current character before
    /// stopping", which is the character already in the shift register).
    fn transmitting(&self) -> bool {
        self.cr & (CR_UARTEN | CR_TXE) == CR_UARTEN | CR_TXE
    }

    /// Whether a character beginning now is received: the UART and its
    /// receive section enabled.
    fn receiving(&self) -> bool {
        self.cr & (CR_UARTEN | CR_RXE) == CR_UARTEN | CR_RXE
    }

    /// One bit time as a fraction of clk_sys cycles, for `ratio` clk_sys
    /// cycles a clk_peri cycle (as a fraction): `(64 × IBRD + FBRD) / 4`
    /// cycles of clk_peri — the PL011 oversamples sixteen times a divisor in
    /// sixty-fourths (TRM §2.4.3). `None` with no divisor or no clock.
    fn period(&self, ratio: (u128, u128)) -> Option<(u128, u128)> {
        let divisor = u128::from(self.ibrd) * 64 + u128::from(self.fbrd);
        let num = divisor * ratio.0;
        let den = 4 * ratio.1;
        (num != 0 && den != 0).then_some((num, den))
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

/// The transmit and receive lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Line {
    /// The character in the transmit shift register.
    frame: Option<Frame>,
    /// A character whose last stop bit has gone and the host has not taken
    /// yet: the shift register holds it, and `BUSY` stays set, until the
    /// port does — back pressure from a host that is not draining.
    owed: Option<u8>,
    /// When the shift register last went free.
    free_at: u64,
    cfg: Config,
    /// The clk_sys cycles to a clk_peri cycle, as a fraction, that the
    /// frames in the transmitter run on: taken from the clock tree when it
    /// starts from rest, and kept while the FIFO feeds it frames back to
    /// back — so that when a frame is worked out never decides its length.
    clock: (u128, u128),
    /// When the receive timeout after the last character received comes,
    /// and whether it is still to come.
    rt_due: u64,
    rt_armed: bool,
    /// The PL011's count of received characters as last seen. Derived.
    rx_count: u64,
    /// Since when a selected RX pin has been held low from outside.
    rx_low_since: Option<u64>,
    /// That low has already been received as a break.
    broke: bool,
    /// The character the receiver is in the middle of.
    rx: Option<RxFrame>,
    /// The RX line was last seen low: the next start bit needs an edge.
    rx_space: bool,
    /// The character the host is sending, at the line's rate.
    host: Option<HostFrame>,
    /// When the host's end of the line is free to start another: the end
    /// of the last character it sent.
    host_free: u64,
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
}

/// The far end of the PL011's character port: the host, reached only
/// through the pins. The timed PL011 never offers it a character — the
/// transmitter here does ([`Interposer::deliver`]) — and takes characters
/// from it only while a pin carries RX in. The masks it reads are the
/// functions' lock-free ones, because the PL011 calls it with its own lock
/// held.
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
    /// `line.frame` or `line.owed` is set: the shift register is busy.
    busy: AtomicBool,
    /// The transmit FIFO may hold a character the shift register has not
    /// taken: set by a `UARTDR` write, worked out again after each step.
    queued: AtomicBool,
    /// `line.owed` is set.
    owed: AtomicBool,
    /// The end of `line.frame`, or never.
    tx_until: AtomicU64,
    /// `line.rt_armed` is set.
    rt_armed: AtomicBool,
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
    /// When `line.host` arrives, or never.
    host_at: AtomicU64,
    /// Characters whose frames have gone and the port has not yet taken:
    /// the host's, not the machine's (module docs, "The host's end of the
    /// line").
    backlog: Mutex<VecDeque<u8>>,
    /// `backlog` is not empty.
    backlogged: AtomicBool,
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
            queued: AtomicBool::new(false),
            owed: AtomicBool::new(false),
            tx_until: AtomicU64::new(NEVER),
            rt_armed: AtomicBool::new(false),
            cts_high: AtomicBool::new(false),
            rx_low: AtomicBool::new(false),
            rx_busy: AtomicBool::new(false),
            rx_closed: AtomicBool::new(false),
            dirty: AtomicBool::new(false),
            host_at: AtomicU64::new(NEVER),
            // Held across the port's own lock, which is a leaf.
            backlog: Mutex::with_rank(LockRank::DEVICE, VecDeque::new()),
            backlogged: AtomicBool::new(false),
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

    /// Republish the flags that mirror `line`.
    fn mirror(&self, line: &Line) {
        self.busy
            .store(line.frame.is_some() || line.owed.is_some(), Ordering::Release);
        self.tx_until
            .store(line.frame.map_or(NEVER, |f| f.end()), Ordering::Release);
        self.owed.store(line.owed.is_some(), Ordering::Release);
        self.rt_armed.store(line.rt_armed, Ordering::Release);
        self.host_at
            .store(line.host.map_or(NEVER, |h| h.arrives()), Ordering::Release);
    }

    /// Hand `byte` to the port, after whatever it still owes: `false` only
    /// when the port and the backlog are both full.
    fn send(&self, byte: u8) -> bool {
        if !self.backlogged.load(Ordering::Acquire) && self.port.write_byte(byte) {
            return true;
        }
        let mut backlog = self.backlog.lock();
        Self::flush_locked(&self.port, &mut backlog);
        let sent = if backlog.is_empty() && self.port.write_byte(byte) {
            true
        } else if backlog.len() < BACKLOG {
            backlog.push_back(byte);
            true
        } else {
            false
        };
        self.backlogged.store(!backlog.is_empty(), Ordering::Release);
        sent
    }

    /// Offer the port what it is owed.
    fn flush_backlog(&self) {
        if !self.backlogged.load(Ordering::Acquire) {
            return;
        }
        let mut backlog = self.backlog.lock();
        Self::flush_locked(&self.port, &mut backlog);
        self.backlogged.store(!backlog.is_empty(), Ordering::Release);
    }

    fn flush_locked(port: &Arc<dyn CharDevice>, backlog: &mut VecDeque<u8>) {
        while let Some(&byte) = backlog.front() {
            if !port.write_byte(byte) {
                break;
            }
            backlog.pop_front();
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
        // The timed PL011 never transmits through its port; the shift
        // register here does, at the end of each frame.
        self.port.write(src)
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
}

/// The interposer: whole-register accesses forwarded to the PL011's own
/// register file, with an alias write turned into a read-modify-write —
/// and the line, which keeps the time the PL011 model does not.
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
    /// The `clocks` the bit time is worked out from: clk_peri and clk_sys.
    rates: Mutex<Option<Arc<Rates>>>,
    /// The lock-free half of the lazy contract: where the block stands in
    /// its clock domain (clk_sys), and its next event.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// A scheduler handle is attached: an access is placed with it.
    scheduled: AtomicBool,
    /// The TX pins were last reported as carrying a frame
    /// ([`PinBank::set_live`]).
    tx_live: AtomicBool,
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
    /// "All request signals are de-asserted if the UART is disabled or the
    /// relevant DMA enable bit ... is cleared" (§12.1.5).
    fn refresh_dreq(&self) {
        let lines = self.dreq.lock().clone();
        if lines.iter().all(Option::is_none) {
            return;
        }
        let peek = MemAttrs::DEBUG;
        let (Ok(fr), Ok(dmacr), Ok(cr), Ok(mis)) = (
            self.read_word(UARTFR, peek),
            self.read_word(UARTDMACR, peek),
            self.read_word(UARTCR, peek),
            self.read_word(UARTMIS, peek),
        ) else {
            return;
        };
        let on = cr & CR_UARTEN != 0;
        // `DMAONERR`: "the DMA receive request outputs ... are disabled when
        // the UART error interrupt is asserted" (§12.1.5, Table 1095) —
        // `UARTEINTR`, a masked source like every interrupt output
        // (§12.1.6.6) — and "remain inactive until the UARTEINTR is
        // cleared".
        let rx_held = dmacr & DMACR_DMAONERR != 0 && mis & INT_ERRORS != 0;
        let levels = [
            on && dmacr & DMACR_TXDMAE != 0 && fr & FR_TXFF == 0,
            on && dmacr & DMACR_RXDMAE != 0 && fr & FR_RXFE == 0 && !rx_held,
        ];
        for (line, level) in lines.iter().zip(levels) {
            if let Some(line) = line {
                line.set(Level::from_bool(level));
            }
        }
    }

    /// The clk_sys cycles to a clk_peri cycle now, as a fraction: from the
    /// `clocks`' rates, or one when the board gave none.
    fn clock_ratio(&self) -> (u128, u128) {
        let rates = self.rates.lock().clone();
        match rates {
            Some(rates) => {
                let (sys, peri) = (rates.hz(Clock::SYS), rates.hz(Clock::PERI));
                (
                    u128::from(sys.num()) * u128::from(peri.den()),
                    u128::from(sys.den()) * u128::from(peri.num()),
                )
            }
            None => (1, 1),
        }
    }

    /// One bit time in clk_sys ticks, for `cfg`, on the clocks as they are.
    fn period(&self, cfg: Config) -> Option<(u128, u128)> {
        cfg.period(self.clock_ratio())
    }

    /// Where an access stands on clk_sys: the accessing processor's own
    /// instant, never behind where the block stands.
    fn access_now(&self, pins: Option<&Pins>, attrs: MemAttrs) -> u64 {
        let tick = self.tick.load(Ordering::Relaxed);
        if self.scheduled.load(Ordering::Relaxed) {
            // `None`: caught up to the access already, or in flight.
            return self
                .lazy
                .accessor_tick(attrs.requester.0)
                .map_or(tick, |at| at.max(tick));
        }
        pins.map_or(tick, |p| p.bank.now(attrs.requester.0).max(tick))
    }

    /// Whether a step at `now` could move anything: lock-free, and `false`
    /// for a poll of `BUSY` in the middle of a frame.
    #[inline]
    fn due(&self, now: u64) -> bool {
        let tap = &self.tap;
        now >= tap.tx_until.load(Ordering::Acquire)
            && (tap.busy.load(Ordering::Acquire) || tap.queued.load(Ordering::Acquire))
            || tap.owed.load(Ordering::Acquire)
            || tap.rt_armed.load(Ordering::Acquire)
            || tap.rx_low.load(Ordering::Acquire)
            || tap.rx_busy.load(Ordering::Acquire)
            || now >= tap.host_at.load(Ordering::Acquire)
    }

    /// Whether anything on the line moves with time alone: a character in
    /// or for the shift register, a receive timeout to come, a character
    /// arriving on the RX pin.
    #[inline]
    fn active(&self) -> bool {
        let tap = &self.tap;
        tap.busy.load(Ordering::Acquire)
            || tap.queued.load(Ordering::Acquire)
            || tap.rt_armed.load(Ordering::Acquire)
            || tap.rx_low.load(Ordering::Acquire)
            || tap.rx_busy.load(Ordering::Acquire)
            || tap.host_at.load(Ordering::Acquire) != NEVER
    }

    /// Bring the line to `now`: what the RX pin owes, the transmitter, the
    /// receive timeout. Called with no lock held.
    /// Returns whether anything may have moved — `false` only when nothing
    /// did, which is what lets a poll of `UARTFR` between two frame ends
    /// cost no more than the read.
    fn step(&self, pins: Option<&Pins>, now: u64) -> bool {
        let mut moved = false;
        if let Some(pins) = pins
            && (self.tap.rx_low.load(Ordering::Acquire) || self.tap.rx_busy.load(Ordering::Acquire))
        {
            self.rx_due(pins, now);
            moved = true;
        }
        if self.tap.busy() || self.tap.queued.load(Ordering::Acquire) {
            moved |= self.tx_advance(pins, now);
        }
        if self.tap.host_at.load(Ordering::Acquire) <= now {
            moved |= self.host_rx(now, false);
        }
        if self.tap.rt_armed.load(Ordering::Acquire) {
            moved |= self.rt_check(now);
        }
        moved
    }

    /// The host's end of the line, to `now`: each character it is sending
    /// enters the receive FIFO at the middle of its stop bit — or overruns
    /// a full one (§12.1.8, `UARTDR.OE`) — and while the port has more the
    /// next follows at the end of that frame, back to back, as a terminal
    /// at the same rate sends them. With `start` set an idle line also
    /// takes a waiting character, which starts at `now`: where the
    /// scheduler caught the block up after the host sent it. Returns
    /// whether anything moved. Called with no lock held.
    fn host_rx(&self, now: u64, start: bool) -> bool {
        let mut moved = false;
        loop {
            let frame = {
                let mut line = self.tap.line.lock();
                match line.host {
                    Some(frame) if frame.arrives() <= now => {
                        line.host = None;
                        line.host_free = frame.end();
                        self.tap.mirror(&line);
                        frame
                    }
                    _ => break,
                }
            };
            self.dev.receive_framed(frame.byte, false, false);
            self.note_received(frame.arrives(), Some((frame.num, frame.den)));
            moved = true;
            // RTS flow control: a FIFO at its watermark says stop.
            self.drive_rts(self.tap.pins().as_deref());
            // The next, if the host has one, back to back.
            if !self.host_start(frame.end(), true) {
                break;
            }
        }
        if start && self.tap.host_at.load(Ordering::Acquire) == NEVER {
            moved |= self.host_start(now, false);
        }
        if moved {
            self.refresh_dreq();
        }
        moved
    }

    /// Take the port's next character onto the line at `at` (no earlier
    /// than the end of the last), if the receiver would hear one: open
    /// through a pin, enabled, not in loopback (whose receiver hears the
    /// transmitter alone), and not held in reset. Without a divisor there
    /// is no bit clock to pace a line by, and what the port has arrives at
    /// once, as it did before the line was paced. Returns whether anything
    /// moved.
    fn host_start(&self, at: u64, chained: bool) -> bool {
        if self.reset.held() {
            return false;
        }
        let cfg = self.tap.line.lock().cfg;
        if !cfg.receiving() || cfg.cr & CR_LBE != 0 || !self.tap.rx_open() {
            return false;
        }
        if cfg.cr & CR_RTSEN != 0 && self.rts_high(cfg) {
            // RTS flow control has said stop: "The transmission of data is
            // expected to cease after the current character" (§12.1.4.1).
            return false;
        }
        let Some((num, den)) = self.period(cfg) else {
            if chained || CharDevice::input_pending(&*self.tap) == Some(false) {
                return false;
            }
            let before = self.dev.received();
            self.dev.pump();
            self.note_received(at, None);
            return self.dev.received() != before;
        };
        let Some(byte) = CharDevice::read_byte(&*self.tap) else {
            return false;
        };
        let mut line = self.tap.line.lock();
        let start = at.max(line.host_free);
        line.host = Some(HostFrame {
            byte,
            start,
            num,
            den,
            lcr_h: cfg.lcr_h,
        });
        self.tap.mirror(&line);
        true
    }

    /// Run the transmitter to `now`: each frame in the shift register ends
    /// at its last stop bit, where its character goes to the host (or, in
    /// loopback, to this UART's own receiver), and the next character in
    /// the FIFO starts there — back to back while the FIFO supplies them,
    /// `UARTEN` and `TXE` are set and `nUARTCTS` allows (§12.1.4.2: "checks
    /// the nUARTCTS signal before transmitting each byte"). A character
    /// that finds the shift register free starts at `now`: the instant of
    /// the write that queued it, or that enabled the transmitter, or of the
    /// edge that let `nUARTCTS` go — a transmitter left able to start is
    /// never left idle, and a character never starts before the shift
    /// register is free. Nothing here depends on when a read looked, so a
    /// poll skipped (`core::idle`) or interpreted leaves the same line.
    /// Called with no lock held.
    fn tx_advance(&self, pins: Option<&Pins>, now: u64) -> bool {
        {
            let line = self.tap.line.lock();
            if line.owed.is_none() && line.frame.is_some_and(|f| f.end() > now) {
                // The frame on the wire is not over: nothing can move. What
                // a poll of `BUSY` comes down to.
                return false;
            }
        }
        // A frame just ended: the next starts at its end.
        let mut chained = false;
        let mut settled = 0u64;
        loop {
            let mut line = self.tap.line.lock();
            if let Some(byte) = line.owed {
                drop(line);
                if !self.deliver(pins, byte) {
                    break;
                }
                self.dev.tx_done();
                let mut line = self.tap.line.lock();
                line.owed = None;
                // Free from when the host took it.
                line.free_at = line.free_at.max(now);
                self.tap.mirror(&line);
                self.tap.dirty.store(true, Ordering::Release);
                continue;
            }
            if let Some(frame) = line.frame {
                let end = frame.end();
                if end > now {
                    break;
                }
                if settled < end
                    && self.tx_live.load(Ordering::Acquire)
                    && let Some(pins) = pins
                    && pins.bank.lazy_pins() & pins.tx_selected() != 0
                {
                    // About to be forgotten: the bank latches the edges it
                    // made on a TX pin nobody observes first.
                    settled = end;
                    drop(line);
                    pins.bank.settle_lazy(end);
                    continue;
                }
                line.frame = None;
                line.free_at = end;
                drop(line);
                self.tap.dirty.store(true, Ordering::Release);
                if !self.complete(pins, frame, end) {
                    let mut line = self.tap.line.lock();
                    line.owed = Some(frame.byte);
                    self.tap.mirror(&line);
                    break;
                }
                chained = true;
                continue;
            }
            let cfg = line.cfg;
            if !cfg.transmitting()
                || (cfg.cr & CR_CTSEN != 0 && self.tap.cts_high.load(Ordering::Acquire))
            {
                break;
            }
            let start = if chained {
                line.free_at
            } else {
                line.free_at.max(now)
            };
            let kept = line.clock;
            drop(line);
            // From rest, the clocks as they are; back to back, the ones the
            // frame before ran on.
            let clock = if chained { kept } else { self.clock_ratio() };
            let Some(byte) = self.dev.tx_pop() else {
                break;
            };
            let period = cfg.period(clock);
            let mut line = self.tap.line.lock();
            line.clock = clock;
            line.frame = Some(match period {
                Some((num, den)) => Frame {
                    byte,
                    pattern: cfg.pattern(byte),
                    nbits: cfg.frame_bits(),
                    start,
                    num,
                    den,
                },
                // No divisor programmed: no bit clock to time a frame by,
                // and the character goes at once.
                None => Frame {
                    byte,
                    pattern: 0,
                    nbits: 0,
                    start,
                    num: 0,
                    den: 1,
                },
            });
            self.tap.mirror(&line);
            self.tap.dirty.store(true, Ordering::Release);
            chained = false;
        }
        let queued = self.dev.tx_queued() != 0;
        {
            let line = self.tap.line.lock();
            self.tap.mirror(&line);
            self.tap.queued.store(queued, Ordering::Release);
        }
        self.relive(pins);
        true
    }

    /// Tell the bank whether the TX pins carry a frame: a waveform, which a
    /// read of a pin nobody observes asks after at its own instant. Called
    /// with no lock held.
    fn relive(&self, pins: Option<&Pins>) {
        let live = self.tap.busy();
        if self.tx_live.load(Ordering::Acquire) == live {
            return;
        }
        let owned = if pins.is_none() { self.tap.pins() } else { None };
        if let Some(pins) = pins.or(owned.as_deref()) {
            self.tx_live.store(live, Ordering::Release);
            let on = |mask: u64| if live { mask } else { 0 };
            pins.bank.set_live(&pins.main, pins.tx[0], on(pins.tx[0]));
            pins.bank.set_live(&pins.aux, pins.tx[1], on(pins.tx[1]));
        }
    }

    /// A character's last stop bit has gone, at `at`. Returns `false` when
    /// the host would not take it, which keeps it in the shift register.
    fn complete(&self, pins: Option<&Pins>, frame: Frame, at: u64) -> bool {
        let byte = frame.byte;
        let cfg = self.tap.line.lock().cfg;
        if cfg.cr & CR_LBE != 0 {
            // Loopback: "the UARTTXD path is fed through to the UARTRXD
            // path", and nothing leaves the chip.
            if cfg.receiving() {
                self.dev.receive_framed(byte, false, false);
                self.note_received(at, Some((frame.num, frame.den)));
            }
        } else if !self.deliver(pins, byte) {
            return false;
        }
        self.dev.tx_done();
        true
    }

    /// Hand a character that has left the shift register to the host — if
    /// a pad carries it anywhere. `false` if the host would not take it.
    fn deliver(&self, pins: Option<&Pins>, byte: u8) -> bool {
        match pins {
            Some(pins) if !(pins.tx_carried() || self.tap.qspi_tx()) => true,
            _ => self.tap.send(byte),
        }
    }

    /// Note that characters may have entered the receive FIFO at `at`, at
    /// a bit time of `bit` (the frame's own, or the clocks' as they are):
    /// the receive timeout counts 32 of those from the last of them.
    fn note_received(&self, at: u64, bit: Option<(u128, u128)>) {
        let count = self.dev.received();
        let cfg = self.tap.line.lock().cfg;
        let bit = bit.or_else(|| self.period(cfg));
        let due = bit.map_or(at, |(num, den)| {
            at.saturating_add((RT_BITS * num / den.max(1)) as u64)
        });
        let mut line = self.tap.line.lock();
        if count != line.rx_count {
            line.rx_count = count;
            line.rt_due = due;
            line.rt_armed = true;
            self.tap.mirror(&line);
        }
    }

    /// When the receive timeout after the last character received comes,
    /// if it is still to come.
    fn rt_deadline(&self) -> Option<u64> {
        let line = self.tap.line.lock();
        line.rt_armed.then_some(line.rt_due)
    }

    /// "The receive timeout interrupt is asserted when the receive FIFO is
    /// not empty and no more data is received during a 32-bit period"
    /// (§12.1.6.4). Called with no lock held.
    fn rt_check(&self, now: u64) -> bool {
        match self.rt_deadline() {
            Some(due) if due <= now => {}
            _ => return false,
        }
        {
            let mut line = self.tap.line.lock();
            line.rt_armed = false;
            self.tap.mirror(&line);
        }
        self.dev.raise_timeout();
        true
    }

    /// Work out and publish the next tick something happens at with no
    /// access to prompt it: the end of the frame in the shift register, and
    /// the receive timeout when its interrupt is enabled (otherwise it is
    /// worked out at the next read). Called with no lock held.
    fn republish(&self) {
        let rt_enabled = self
            .read_word(UARTIMSC, MemAttrs::DEBUG)
            .is_ok_and(|imsc| imsc & INT_RT != 0);
        let mut next = self
            .tap
            .line
            .lock()
            .frame
            .map_or(NEVER, |frame| frame.end());
        if rt_enabled && let Some(due) = self.rt_deadline() {
            next = next.min(due);
        }
        next = next.min(self.tap.host_at.load(Ordering::Acquire));
        let tick = self.tick.load(Ordering::Relaxed);
        self.next_event.store(
            if next == NEVER {
                NEVER
            } else {
                next.max(tick.saturating_add(1))
            },
            Ordering::Relaxed,
        );
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NEVER => None,
            at => Some(at),
        }
    }

    /// Copy the registers that shape the line out of the PL011. Called with
    /// no lock held.
    fn load_config(&self) -> bool {
        let peek = MemAttrs::DEBUG;
        let cfg = Config {
            lcr_h: self.read_word(UARTLCR_H, peek).unwrap_or(0),
            cr: self.read_word(UARTCR, peek).unwrap_or(0),
            ibrd: self.read_word(UARTIBRD, peek).unwrap_or(0),
            fbrd: self.read_word(UARTFBRD, peek).unwrap_or(0),
        };
        let mut line = self.tap.line.lock();
        let changed = line.cfg != cfg;
        line.cfg = cfg;
        changed
    }

    /// The registers moved: take them and, if `live`, put the static levels
    /// on the mux: TX idle or breaking, `nUARTRTS`. Not live is a restore,
    /// where what the mux was last presented with is the bank's to put
    /// back. Called with no lock held.
    fn reconfigure(&self, pins: Option<&Pins>, live: bool) {
        let changed = self.load_config();
        let Some(pins) = pins else {
            return;
        };
        if !live {
            return;
        }
        let cfg = self.tap.line.lock().cfg;
        // A frame on a watched wire is the waveform's to present.
        let tx = if self.tap.busy() && pins.tx_watched() {
            [0, 0]
        } else {
            pins.tx
        };
        let idle = cfg.lcr_h & LCRH_BRK == 0;
        let rts_high = self.rts_high(cfg);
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

    /// Whether `nUARTRTS` is high (de-asserted): neither `UARTCR.RTS` nor
    /// RTS flow control asserts it — the latter only while the receive FIFO
    /// is below its watermark (§12.1.4.1).
    fn rts_high(&self, cfg: Config) -> bool {
        if cfg.cr & CR_RTSEN != 0 {
            !self.dev.rx_below_trigger()
        } else {
            cfg.cr & CR_RTS == 0
        }
    }

    /// With RTS flow control on, put `nUARTRTS` where the receive FIFO
    /// says. Called with no lock held; one lock and a compare otherwise.
    fn drive_rts(&self, pins: Option<&Pins>) -> bool {
        let cfg = self.tap.line.lock().cfg;
        if cfg.cr & CR_RTSEN == 0 {
            return false;
        }
        let high = self.rts_high(cfg);
        if let Some(pins) = pins {
            pins.bank.drive_function(
                &pins.main,
                pins.rts,
                if high { pins.rts } else { 0 },
                pins.rts,
            );
        }
        !high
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
                // A falling edge on an idle line is a start bit — to a
                // receiver that is on (TRM §3.3.8: one switched off in the
                // middle of a character completes it).
                let enabled = line.cfg.receiving();
                if low && !line.rx_space && line.rx.is_none() && done.is_none() && enabled {
                    let cfg = line.cfg;
                    drop(line);
                    let period = self.period(cfg);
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
                self.note_received(now, None);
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
                self.tx_advance(Some(pins), pins.bank.latest());
                self.settled(Some(pins));
            }
        }
    }

    /// If a frame began or ended on the TX line, tell the bank — if
    /// somebody watches the pin, the line's future changed. A line no
    /// frame is left on goes back to its idle level here, because a pin
    /// that has stopped being observed is not one the bank will ask about.
    /// Called with no lock held.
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
        if pins.tx_watched() {
            pins.bank.wave_changed();
        }
    }

    /// After a step: the pins told, the requests driven, the next event
    /// published. Called with no lock held.
    fn settled(&self, pins: Option<&Pins>) {
        if let Some(pins) = pins {
            self.line_changed(pins);
        } else {
            self.tap.dirty.store(false, Ordering::Release);
        }
        self.refresh_dreq();
        self.republish();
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
        self.note_received(frame.end(), Some((frame.num, frame.den)));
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
    fn rx_deadline(&self) -> Option<u64> {
        if !self.tap.rx_busy.load(Ordering::Acquire) && !self.tap.rx_low.load(Ordering::Acquire) {
            return None;
        }
        let (cfg, frame, since, broke) = {
            let line = self.tap.line.lock();
            (line.cfg, line.rx, line.rx_low_since, line.broke)
        };
        let ends = frame.map(|f| f.end());
        let breaks = match (since, broke) {
            (Some(since), false) if cfg.receiving() => self.period(cfg).map(|(num, den)| {
                since.saturating_add((u128::from(cfg.frame_bits()) * num / den) as u64)
            }),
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
        let frame = self.period(cfg).map_or(0, |(num, den)| {
            (u128::from(cfg.frame_bits()) * num / den) as u64
        });
        if cfg.receiving() && now >= since.saturating_add(frame) {
            {
                let mut line = self.tap.line.lock();
                line.broke = true;
                // The zeros it sampled on the way were this break.
                line.rx_zeros = false;
            }
            self.dev.receive_break();
            self.note_received(now, None);
            self.refresh_dreq();
        }
    }

    /// Forget the lines, for a reset of the block. Where the block stands
    /// in time, and what the RX pin is doing, are not the block's.
    fn reset_lines(&self) {
        let received = self.dev.received();
        {
            let mut line = self.tap.line.lock();
            let since = line.rx_low_since;
            let space = line.rx_space;
            let free_at = line.free_at;
            let host_free = line.host_free;
            *line = Line {
                rx_low_since: since,
                rx_space: space,
                free_at,
                host_free,
                rx_count: received,
                ..Line::default()
            };
            self.tap.mirror(&line);
        }
        self.tap.queued.store(false, Ordering::Release);
        self.tap.rx_busy.store(false, Ordering::Release);
        let pins = self.tap.pins();
        self.reconfigure(pins.as_deref(), true);
        if let Some(pins) = pins
            && pins.tx_watched()
        {
            pins.bank.wave_changed();
        }
        self.republish();
    }

    /// Catch up to `tick` of clk_sys: the line's due events, and the host's
    /// characters, which arrive where the scheduler catches the block up.
    /// Costs a few loads when the line is quiet and the host sent nothing.
    fn advance_to(&self, tick: u64) {
        if tick <= self.tick.load(Ordering::Relaxed) {
            return;
        }
        self.tick.store(tick, Ordering::Relaxed);
        if self.reset.held() {
            // A UART held in reset has no receiver to fill and nothing to
            // send: what the host sent waits in the port.
            return;
        }
        self.tap.flush_backlog();
        let active = self.active();
        // A character the host sent while its end of the line was idle
        // starts here; one following another is the line's own event.
        let input = self.tap.host_at.load(Ordering::Acquire) == NEVER
            && CharDevice::input_pending(&*self.tap) != Some(false);
        if !active && !input {
            return;
        }
        let pins = self.tap.pins();
        if active {
            self.step(pins.as_deref(), tick);
        }
        if input {
            self.host_rx(tick, true);
        }
        self.settled(pins.as_deref());
    }
}

impl PinWave for Interposer {
    fn wave(&self, tick: u64, asked: u64) -> Option<u64> {
        self.wave_at(tick, asked, false)
    }

    fn wave_any(&self, tick: u64, asked: u64) -> Option<u64> {
        self.wave_at(tick, asked, true)
    }
}

impl Interposer {
    /// [`PinWave::wave`], and with `any` the TX pin's next change whether
    /// or not anybody watches it ([`PinWave::wave_any`]).
    fn wave_at(&self, tick: u64, asked: u64, any: bool) -> Option<u64> {
        let pins = self.tap.pins()?;
        // The receive line keeps its time on the bank's clock too: nothing
        // on a pin changes at the middle of a stop bit, and it is still the
        // instant the character exists from.
        self.rx_due(&pins, tick);
        let rx = self.rx_deadline();
        if asked & pins.tx_selected() == 0 {
            return rx;
        }
        if self.tap.busy() || self.tap.queued.load(Ordering::Acquire) {
            // A frame ended: the host gets its character and the next one
            // in the FIFO starts where this one stopped.
            self.tx_advance(Some(&pins), tick);
            self.refresh_dreq();
            self.republish();
            if let Some(handle) = self.lazy.handle() {
                handle.event_moved();
            }
        }
        let (level, next) = self.tap.level(tick);
        let _ = self.tap.take_dirty();
        let out = if level { u64::MAX } else { 0 };
        pins.bank.present(&pins.main, pins.tx[0], out, u64::MAX);
        pins.bank.present(&pins.aux, pins.tx[1], out, u64::MAX);
        match (next.filter(|_| any || pins.tx_watched()), rx) {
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
            // A TX pin muxed away from a frame: the bank no longer asks.
            self.reconfigure(Some(&pins), true);
        }
    }
}

impl RegBlock for Interposer {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        if offset == UARTPERIPHID2 {
            return Ok(PERIPHID2_R1P5);
        }
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
            if self.active() {
                // Answered where the reading processor stands: a poll of
                // BUSY sees the last stop bit go on its own cycle.
                let unscheduled = !self.scheduled.load(Ordering::Relaxed);
                let pins = if unscheduled { self.tap.pins() } else { None };
                let now = self.access_now(pins.as_deref(), attrs);
                if self.due(now) {
                    let pins = if unscheduled { pins } else { self.tap.pins() };
                    if self.step(pins.as_deref(), now) {
                        self.settled(pins.as_deref());
                    }
                }
            }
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
            if offset == UARTDR {
                // A read of `UARTDR` may have emptied the receive FIFO.
                self.refresh_dreq();
                let pins = self.tap.pins();
                if self.drive_rts(pins.as_deref())
                    && self.tap.host_at.load(Ordering::Acquire) == NEVER
                {
                    // Drained below the watermark: the host goes on.
                    let now = self.access_now(pins.as_deref(), attrs);
                    self.host_rx(now, true);
                    self.republish();
                }
            }
            self.lazy.settle(self.next_event_tick());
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
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let pins = self.tap.pins();
        let pins = pins.as_deref();
        // The write happens at the writer's own instant: first whatever the
        // line owed up to then.
        let now = self.access_now(pins, attrs);
        if self.active() {
            self.step(pins, now);
        }
        let written = self.pl011.write(offset, &value.to_le_bytes(), attrs);
        if written.is_ok() {
            if offset == UARTDR {
                self.tap.queued.store(true, Ordering::Release);
            } else {
                self.reconfigure(pins, true);
            }
            // A character queued, a transmitter enabled: from this
            // instant.
            self.step(pins, now);
        }
        self.settled(pins);
        self.lazy.settle(self.next_event_tick());
        written
    }

    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn steady_reg(&self, offset: u64) -> bool {
        // `UARTFR` reads without a side effect, at the reader's own instant,
        // and moves only at a frame's end — the block's own event — or with
        // a write, a pin edge or the host's characters, which arrive where
        // the scheduler catches the block up: so a poll of `TXFF` or `BUSY`
        // may be skipped to the frame's end. Not while a character arrives
        // on the RX pin (its stop bit is the bank's event, not this
        // block's), nor while the host holds the shift register up.
        offset == UARTFR
            && !self.tap.owed.load(Ordering::Acquire)
            && !self.tap.rx_busy.load(Ordering::Acquire)
            && !self.tap.rx_low.load(Ordering::Acquire)
    }
}

impl Resettable for Interposer {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        // Whatever the block was doing up to this instant, it did.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn line_reset(&self) {
        // The PL011's reset is its registers and FIFOs and nothing of the
        // host's: exactly what the line reaches. A character in the shift
        // register goes with them.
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
        pl011.set_timed(true);
        // "The UART uses two 32-byte FIFOs" (§12.1.2).
        pl011.set_fifo_depth(FIFO_DEPTH_R1P5);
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
        });
        {
            let mut held = self.interposer.tap.pins.lock();
            if held.is_some() {
                return false;
            }
            *held = Some(Arc::clone(&pins));
        }
        if rates.is_some() {
            *self.interposer.rates.lock() = rates;
        }
        self.interposer.tap.attached.store(true, Ordering::Release);
        bank.wave_source(Arc::downgrade(&self.interposer) as Weak<dyn PinWave>);
        bank.watch(
            Arc::downgrade(&self.interposer) as Weak<dyn PinClient>,
            pins.rx[0] | pins.rx[1] | pins.cts,
        );
        self.interposer.reconfigure(Some(&pins), true);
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
            rates: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: LazyLink::new(),
            scheduled: AtomicBool::new(false),
            tx_live: AtomicBool::new(false),
        });
        interposer.load_config();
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
            byte: 0,
            pattern: 0,
            nbits: 0,
            start: 0,
            num: 0,
            den: 1,
        });
        w.write_bool(line.frame.is_some())?;
        w.write_u8(frame.byte)?;
        w.write_u32(frame.pattern)?;
        w.write_u32(frame.nbits)?;
        w.write_u64(frame.start)?;
        for part in [frame.num, frame.den] {
            w.write_u64((part >> 64) as u64)?;
            w.write_u64(part as u64)?;
        }
        w.write_bool(line.owed.is_some())?;
        w.write_u8(line.owed.unwrap_or(0))?;
        w.write_u64(line.free_at)?;
        w.write_bool(self.pl011.shifting())?;
        for part in [line.clock.0, line.clock.1] {
            w.write_u64((part >> 64) as u64)?;
            w.write_u64(part as u64)?;
        }
        w.write_u64(line.rt_due)?;
        w.write_bool(line.rt_armed)?;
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
        w.write_bool(line.rx_zeros)?;
        w.write_u64(self.interposer.tick.load(Ordering::Relaxed))?;
        w.write_bool(line.host.is_some())?;
        let host = line.host.unwrap_or(HostFrame {
            byte: 0,
            start: 0,
            num: 0,
            den: 1,
            lcr_h: 0,
        });
        w.write_u8(host.byte)?;
        w.write_u64(host.start)?;
        for part in [host.num, host.den] {
            w.write_u64((part >> 64) as u64)?;
            w.write_u64(part as u64)?;
        }
        w.write_u32(host.lcr_h)?;
        w.write_u64(line.host_free)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.interposer.reset.load(r)?;
        self.pl011.load(r)?;
        let framed = r.read_bool()?;
        let byte = r.read_u8()?;
        let pattern = r.read_u32()?;
        let nbits = r.read_u32()?.min(32);
        let start = r.read_u64()?;
        let mut wide = || -> Result<u128> {
            Ok((u128::from(r.read_u64()?) << 64) | u128::from(r.read_u64()?))
        };
        let (num, den) = (wide()?, wide()?.max(1));
        let owed = r.read_bool()?;
        let owed_byte = r.read_u8()?;
        let free_at = r.read_u64()?;
        let shifting = r.read_bool()?;
        let mut wide = || -> Result<u128> {
            Ok((u128::from(r.read_u64()?) << 64) | u128::from(r.read_u64()?))
        };
        let clock = (wide()?, wide()?);
        let rt_due = r.read_u64()?;
        let rt_armed = r.read_bool()?;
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
        let tick = r.read_u64()?;
        let sending = r.read_bool()?;
        let host_byte = r.read_u8()?;
        let host_start = r.read_u64()?;
        let mut wide = || -> Result<u128> {
            Ok((u128::from(r.read_u64()?) << 64) | u128::from(r.read_u64()?))
        };
        let (host_num, host_den) = (wide()?, wide()?.max(1));
        let host = HostFrame {
            byte: host_byte,
            start: host_start,
            num: host_num,
            den: host_den,
            lcr_h: r.read_u32()? & 0xff,
        };
        let host_free = r.read_u64()?;
        self.pl011.set_shifting(shifting);
        let rx_count = self.pl011.received();
        let tap = &self.interposer.tap;
        {
            let mut line = tap.line.lock();
            *line = Line {
                frame: framed.then_some(Frame {
                    byte,
                    pattern,
                    nbits,
                    start,
                    num,
                    den,
                }),
                owed: owed.then_some(owed_byte),
                free_at,
                clock,
                rt_due,
                rt_armed,
                rx_count,
                rx_low_since: low.then_some(since),
                broke,
                rx: receiving.then_some(rx),
                rx_space,
                rx_zeros,
                host: sending.then_some(host),
                host_free,
                ..Line::default()
            };
            tap.mirror(&line);
        }
        tap.queued
            .store(self.pl011.tx_queued() != 0, Ordering::Release);
        tap.rx_busy.store(receiving, Ordering::Release);
        self.interposer.tick.store(tick, Ordering::Relaxed);
        // Only what the registers say; the levels on the mux are in the
        // bank's snapshot.
        let pins = tap.pins();
        self.interposer.reconfigure(pins.as_deref(), false);
        self.interposer.refresh_dreq();
        self.interposer.republish();
        Ok(())
    }

    fn after_load(&self) {
        // What the pins deliver is the restored bank's to say.
        if let Some(pins) = self.interposer.tap.pins() {
            self.interposer.inputs(&pins, false);
        }
        // Whether the TX pins carry a frame follows from the restored line.
        let busy = self.interposer.tap.busy();
        self.interposer.tx_live.store(!busy, Ordering::Release);
        self.interposer.relive(None);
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

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.interposer, port, sources)
    }

    fn is_lazy(&self) -> bool {
        // A character takes its frame time on clk_sys, and the guest's poll
        // of `BUSY` is what has to see it end.
        true
    }

    fn current_tick(&self) -> u64 {
        self.interposer.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.interposer.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.interposer.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that an access is answered where its processor stands.
        handle.read_at_readers();
        self.interposer.lazy.attach(handle);
        self.interposer.scheduled.store(true, Ordering::Relaxed);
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
        let rates = match &self.clocks {
            Some(path) => Some(ctx.export_as::<Rates>(path, ExportId::CLOCK_TREE)?),
            None => None,
        };
        let Some(path) = &self.io else {
            *self.interposer.rates.lock() = rates;
            return Ok(());
        };
        let bank = ctx.export_as::<PinBank>(path, PIN_BANK)?;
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
              XOR/SET/CLR aliases, with a transmitter and receive timeout timed on clk_sys",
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
            summary: "accepted for the PL011 inside and unused: the bit time is worked out from \
                      `clocks`",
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
            summary: "the rp.clocks object whose clk_peri and clk_sys turn the baud divisor \
                      into a bit time on clk_sys (default: the two taken as equal)",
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
            cfg: other.cfg,
            rx_count: other.rx_count,
            ..self
        }
    }
}

#[cfg(test)]
mod tests;
