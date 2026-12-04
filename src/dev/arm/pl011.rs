//! The ARM PrimeCell UART (PL011), on the character-device seam.
//!
//! # Source
//!
//! *PrimeCell UART (PL011) Technical Reference Manual*, ARM DDI 0183 — the
//! register summary of chapter 3 and the operation of chapter 2. The
//! identification registers at the top of the window come from the same
//! chapter; they are not decoration, and §"Why the identification registers
//! matter" below says why. No driver of any licence was read.
//!
//! # It is not a 16550 with different offsets
//!
//! [`dev::uart::ns16550`](crate::dev::uart::ns16550) already exists and this
//! is deliberately not a variant of it. The two chips share the *idea* of a
//! UART and nothing else:
//!
//! | | 16550 | PL011 |
//! | --- | --- | --- |
//! | register width | 8 bits, three address lines | 32 bits, a 4 KiB window |
//! | which interrupt | one `IIR` register, a priority encoder | eleven raw bits, masked and cleared individually |
//! | acknowledging one | a side effect of reading `IIR` or `LSR` | an explicit write to `UARTICR` |
//! | baud | a 16-bit divisor latch behind `DLAB` | separate integer and fractional divisors |
//! | FIFO | on or off, one bit | on or off, plus a programmable trigger level each way |
//! | how software finds it | writes the scratch register and reads it back | reads eight identification registers |
//!
//! # The register file (TRM chapter 3)
//!
//! ```text
//!   0x000  UARTDR       data: the byte, plus the four error flags on a read
//!   0x004  UARTRSR/ECR  the same four error flags; any write clears them
//!   0x018  UARTFR       flags: RXFE, TXFF, RXFF, TXFE, BUSY
//!   0x020  UARTILPR     IrDA low-power counter (stored, never used)
//!   0x024  UARTIBRD     baud rate divisor, integer part
//!   0x028  UARTFBRD     baud rate divisor, fractional part
//!   0x02c  UARTLCR_H    line control: word length, FIFO enable, parity
//!   0x030  UARTCR       control: UARTEN, TXE, RXE, LBE
//!   0x034  UARTIFLS     FIFO level select: when RXIS and TXIS assert
//!   0x038  UARTIMSC     interrupt mask set/clear
//!   0x03c  UARTRIS      raw interrupt status
//!   0x040  UARTMIS      masked interrupt status: RIS & IMSC
//!   0x044  UARTICR      interrupt clear: write ones to clear
//!   0x048  UARTDMACR    DMA control (stored, never used)
//!   0xfe0  UARTPeriphID0-3, then UARTPCellID0-3 at 0xff0
//! ```
//!
//! # Why the identification registers matter
//!
//! On a device tree platform a PL011 is an **AMBA** peripheral, and an AMBA
//! bus does not trust `compatible` alone: it reads the four peripheral
//! identification registers and the four PrimeCell identification registers
//! out of the top of the device's own window and matches the driver against
//! the part number it finds there. A model that returned zero for them is a
//! model whose driver never binds, and the failure looks like "the console
//! node is in the tree and nothing came out of it" — which is the most
//! expensive kind of wrong. So [`PERIPH_ID`] and [`PCELL_ID`] are part of the
//! model, not an afterthought.
//!
//! # Transmission, and why back pressure is modelled
//!
//! A write to `UARTDR` is offered to the [`CharDevice`] immediately. If the
//! host will not take it — a full pipe, a terminal nobody is draining — the
//! byte stays in the transmit FIFO, `TXFF` reads set, and the guest waits
//! exactly as it would on real hardware. Dropping it instead would make the
//! emulated machine faster than any real one and lose output under load. The
//! 16550 model makes the same argument at the same length; it is the same
//! argument.
//!
//! # The receive timeout interrupt
//!
//! `RTIS` (bit 6) is the one a naive model leaves out and then spends an
//! afternoon on. The FIFO trigger level defaults to half full, so a driver
//! that has been handed three characters is never told about them by `RXIS`
//! alone — the receive *timeout* is what says "there is something in the FIFO
//! and no more is coming". This model asserts it whenever the receive FIFO is
//! non-empty, which is a timeout of zero bit periods: earlier than hardware,
//! never later, and a driver cannot tell the difference because the only thing
//! it does about it is drain the FIFO.
//!
//! # The timed transmitter, for a wrapper that keeps time
//!
//! Everything above is this class's own model, which has no notion of a bit
//! time. A wrapper that does — the RP2350's `rp.uart` — switches the model to
//! *timed* ([`Pl011::set_timed`]) and becomes the transmitter and the
//! receive-timeout timer itself, while the register file stays here:
//!
//! * the transmit FIFO is no longer offered to the port: the wrapper takes
//!   characters into its shift register ([`Pl011::tx_pop`]) and says when the
//!   last stop bit has gone ([`Pl011::tx_done`]). `BUSY` is the FIFO not
//!   empty *or* a character in the shift register, as TRM §3.3.3 has it;
//!   `TXFE` is the FIFO alone;
//! * `TXRIS` is the transition the TRM describes rather than a level: it
//!   sets when a character leaving the FIFO takes it through its trigger
//!   level (with the FIFOs off, when the holding register empties), and
//!   clears when writes take the FIFO above it again or through `UARTICR`.
//!   "When the interrupt and the UART is enabled before any data is written
//!   to the transmit FIFO, the interrupt is not set" (the RP2350 datasheet's
//!   §12.1.6.3, reproducing the TRM's interrupt description);
//! * `RTRIS` is latched by the wrapper after 32 idle bit periods
//!   ([`Pl011::raise_timeout`]) and clears when the receive FIFO is read
//!   empty or through `UARTICR` (§12.1.6.4);
//! * `RXRIS` is latched too: it sets when a received character leaves the
//!   FIFO at or above the `RXIFLSEL` level ("the receive FIFO reaches the
//!   programmed trigger level"; with the FIFOs off, any character), and
//!   clears when reads take the FIFO below that level or through
//!   `UARTICR` (§12.1.6.2: "In both cases, you can also clear the
//!   interrupt manually"). A character that arrives with the FIFO already
//!   at or above the level sets it again — the datasheet says "reaches"
//!   and no more, and this is the reading that never leaves a handler
//!   that cleared it by hand with characters unannounced. A change of
//!   `UARTIFLS` alone sets nothing;
//! * the receiver takes from the port only while `UARTEN` and `RXE` are both
//!   set, and loopback is the wrapper's to do at the end of each frame.
//!
//! An untimed `uart.pl011` is exactly as described above.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::value::Width;
use crate::core::wire::{Level, WireId, WireSource};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::realize::Instance;

use super::dt::{DtSource, NodeKind, NodeSpec};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "uart.pl011";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block answers (TRM chapter 3).
pub const REGISTER_WINDOW_LEN: u64 = 0x1000;

/// How deep each FIFO is (TRM §2.3: 16 entries each way).
pub const FIFO_DEPTH: usize = 16;

/// How deep the FIFOs of a later PL011 are: the RP2350's "two 32-byte
/// FIFOs" (its datasheet's §12.1.2, reproducing the r1p5 TRM).
pub const FIFO_DEPTH_R1P5: usize = 32;

/// The character port a machine file gets if it names none.
const DEFAULT_PORT: &str = "console";

/// The `UARTCLK` rate a board reports to its guest by default, in hertz.
///
/// Nothing here divides by it: the character rate is this device's clock
/// domain and the machine file sets that. It exists because a device tree has
/// to name a clock for the driver to enable, and because a driver that
/// computes a divisor from it should get a sane baud rate rather than a
/// division by zero.
const DEFAULT_CLOCK_HZ: u32 = 24_000_000;

// -- UARTFR, offset 0x018 ---------------------------------------------------

/// Clear to send.
const FR_CTS: u32 = 1 << 0;
/// Data set ready.
const FR_DSR: u32 = 1 << 1;
/// Data carrier detect.
const FR_DCD: u32 = 1 << 2;
/// The transmitter is busy shifting a character out.
const FR_BUSY: u32 = 1 << 3;
/// Receive FIFO empty.
const FR_RXFE: u32 = 1 << 4;
/// Transmit FIFO full.
const FR_TXFF: u32 = 1 << 5;
/// Receive FIFO full.
const FR_RXFF: u32 = 1 << 6;
/// Transmit FIFO empty.
const FR_TXFE: u32 = 1 << 7;

// -- UARTCR, offset 0x030 ---------------------------------------------------

/// UART enable.
///
/// Stored and reported, and deliberately **not** gating transmission. An early
/// console writes `UARTDR` without touching `UARTCR` at all, because on real
/// hardware firmware has already enabled the port — so a model that dropped
/// those bytes would lose exactly the output that matters most, the first
/// forty lines a kernel prints.
pub const CR_UARTEN: u32 = 1 << 0;
/// Loopback enable: the transmitter is wired back to the receiver.
pub const CR_LBE: u32 = 1 << 7;
/// Transmit enable.
pub const CR_TXE: u32 = 1 << 8;
/// Receive enable, which does gate the receiver.
pub const CR_RXE: u32 = 1 << 9;

// -- UARTLCR_H, offset 0x02c ------------------------------------------------

/// FIFO enable. With it clear the FIFOs are one byte deep, which is how a
/// PL011 pretends to be a much older part.
const LCRH_FEN: u32 = 1 << 4;

// -- interrupt bits, shared by RIS, MIS, IMSC and ICR ------------------------

/// Receive interrupt: the receive FIFO reached its trigger level.
const INT_RX: u32 = 1 << 4;
/// Transmit interrupt: the transmit FIFO fell to its trigger level.
const INT_TX: u32 = 1 << 5;
/// Receive timeout: there is data in the receive FIFO and no more is coming.
const INT_RT: u32 = 1 << 6;
/// Framing error.
const INT_FE: u32 = 1 << 7;
/// Parity error.
const INT_PE: u32 = 1 << 8;
/// Break error.
const INT_BE: u32 = 1 << 9;
/// Overrun error.
const INT_OE: u32 = 1 << 10;
/// `UARTRSR`: framing error.
const RSR_FE: u32 = 1 << 0;
/// `UARTRSR`: parity error.
const RSR_PE: u32 = 1 << 1;
/// `UARTRSR`: break error.
const RSR_BE: u32 = 1 << 2;
/// Every bit the eleven-bit interrupt registers implement.
const INT_MASK: u32 = 0x7ff;

/// The identification registers at `0xfe0`, one byte each (TRM §3.3).
///
/// Part number `0x011`, designer `0x41` (Arm), revision 2, configuration 0 —
/// the values a PL011 r1p4 reports, split across four registers as
/// `PartNumber0`, `DesignerID0:PartNumber1`, `Revision:DesignerID1` and
/// `Configuration`.
pub const PERIPH_ID: [u8; 4] = [0x11, 0x10, 0x14, 0x00];

/// The PrimeCell identification registers at `0xff0` (TRM §3.3).
///
/// `0xb105f00d` little-endian across four registers, which is the same
/// constant every PrimeCell part reports and is what tells a bus that the
/// four registers below it are a peripheral id at all.
pub const PCELL_ID: [u8; 4] = [0x0d, 0xf0, 0x05, 0xb1];

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct State {
    /// Received bytes waiting to be read.
    rx: VecDeque<u8>,
    /// Bytes the host has not taken yet.
    tx: VecDeque<u8>,
    /// The error flags a `UARTDR` read reports in bits 11:8, and `UARTRSR`
    /// reports in bits 3:0.
    rsr: u32,
    /// Raw interrupt status, the sticky half. `RXIS`, `TXIS` and `RTIS` are
    /// computed from the FIFOs instead — see [`Registers::raw`].
    ris: u32,
    /// Interrupt mask set/clear.
    imsc: u32,
    cr: u32,
    lcr_h: u32,
    ifls: u32,
    ibrd: u32,
    fbrd: u32,
    ilpr: u32,
    dmacr: u32,
    /// Timed only: a character is in the transmit shift register. The
    /// wrapper saves it; this class's own snapshot does not carry it.
    shifting: bool,
    /// How many characters have entered the receive FIFO, ever: for a
    /// wrapper to tell that one arrived. Derived, never saved.
    received: u64,
    /// How deep the FIFOs are with `FEN` set: [`FIFO_DEPTH`], or what a
    /// wrapper set ([`Pl011::set_fifo_depth`]). Configuration.
    full: usize,
}

impl State {
    /// The reset state (TRM chapter 3's reset column), for FIFOs `full`
    /// deep.
    fn new(full: usize) -> State {
        State {
            // Both trigger levels at one half, which is `0b010` in each field.
            ifls: 0x12,
            // `UARTCR` resets with TXE and RXE set and UARTEN clear.
            cr: CR_TXE | CR_RXE,
            full,
            ..State::default()
        }
    }

    /// How deep the FIFOs are right now: `full` with `FEN` set, one without.
    fn depth(&self) -> usize {
        if self.lcr_h & LCRH_FEN != 0 {
            self.full
        } else {
            1
        }
    }
}

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// The interrupt output, at [`LockRank::LEAF`] so it can be taken with
    /// nothing else held.
    out: Mutex<Option<WireSource>>,
    port: Arc<dyn CharDevice>,
    /// The name the port was opened under, for `Debug` and diagnostics.
    port_name: String,
    /// What the device tree reports as `UARTCLK`.
    clock_hz: u32,
    /// A wrapper keeps time for the transmitter and the receive timeout
    /// (module docs, "The timed transmitter"). Configuration, not state.
    timed: AtomicBool,
    /// The net the interrupt pin drives, so the board that describes itself to
    /// its guest can look the number up in its interrupt controller's own pin
    /// table rather than have it written down twice.
    irq_wire: Mutex<Option<WireId>>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("port", &self.port_name);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state).finish(),
            None => s.field("state", &"<in use>").finish(),
        }
    }
}

/// A PL011 UART.
#[derive(Debug)]
pub struct Pl011 {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Pl011 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind, or if one this
    /// class does not know was given.
    pub fn new(props: &Props) -> Result<Pl011> {
        let mut r = props.reader();
        let port_name = r.or("port", String::from(DEFAULT_PORT))?;
        let clock = r.or_range(
            "clock-hz",
            u64::from(DEFAULT_CLOCK_HZ),
            1..=u64::from(u32::MAX),
        )?;
        r.finish()?;
        Ok(Pl011::with_port(
            ports::attach(props, &port_name)?,
            port_name,
            clock as u32,
        ))
    }

    /// Build one against a character device the caller already has.
    #[must_use]
    pub fn with_port(port: Arc<dyn CharDevice>, port_name: String, clock_hz: u32) -> Pl011 {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::new(FIFO_DEPTH)),
            out: Mutex::with_rank(LockRank::LEAF, None),
            port,
            port_name,
            clock_hz,
            timed: AtomicBool::new(false),
            irq_wire: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Pl011 { regs, region }
    }

    /// The name of the character port this device is attached to.
    #[must_use]
    pub fn port_name(&self) -> &str {
        &self.regs.port_name
    }

    /// What the device tree reports as `UARTCLK`, in hertz.
    #[must_use]
    pub fn clock_hz(&self) -> u32 {
        self.regs.clock_hz
    }

    /// The net the interrupt pin drives, or `None` until a board wires it.
    #[must_use]
    pub fn irq_wire(&self) -> Option<WireId> {
        *self.regs.irq_wire.lock()
    }

    /// Move bytes between the chip and the host.
    ///
    /// This is what [`Device::run`] does; a test that is not running a
    /// scheduler calls it directly. Timed, it only fills the receive FIFO.
    pub fn pump(&self) {
        self.regs.pump();
    }

    /// Hand the transmitter and the receive timeout to a wrapper that keeps
    /// time — module docs, "The timed transmitter". Set once, before use.
    pub fn set_timed(&self, timed: bool) {
        self.regs.timed.store(timed, Ordering::Relaxed);
    }

    /// Make the FIFOs `depth` deep with `FEN` set — [`FIFO_DEPTH_R1P5`] for
    /// a part that has the later PL011's — emptying them. Set once, before
    /// use; a reset keeps it.
    pub fn set_fifo_depth(&self, depth: usize) {
        let mut state = self.regs.state.lock();
        state.full = depth.max(1);
        state.rx.clear();
        state.tx.clear();
    }

    /// Timed: take the character at the head of the transmit FIFO into the
    /// shift register, if there is one, latching `TXRIS` if that takes the
    /// FIFO through its trigger level. Called with no lock held.
    pub fn tx_pop(&self) -> Option<u8> {
        let byte = {
            let mut state = self.regs.state.lock();
            let before = state.tx.len();
            let byte = state.tx.pop_front()?;
            state.shifting = true;
            let crossed = if state.lcr_h & LCRH_FEN != 0 {
                let trigger = Registers::tx_trigger(&state);
                before > trigger && before - 1 <= trigger
            } else {
                true
            };
            if crossed {
                state.ris |= INT_TX;
            }
            byte
        };
        self.regs.refresh();
        Some(byte)
    }

    /// Timed: the character in the shift register has gone. Called with no
    /// lock held.
    pub fn tx_done(&self) {
        self.regs.state.lock().shifting = false;
    }

    /// Timed: whether a character is in the shift register.
    #[must_use]
    pub fn shifting(&self) -> bool {
        self.regs.state.lock().shifting
    }

    /// Timed: put the shift register back as a snapshot had it.
    pub fn set_shifting(&self, shifting: bool) {
        self.regs.state.lock().shifting = shifting;
    }

    /// How many characters wait in the transmit FIFO.
    #[must_use]
    pub fn tx_queued(&self) -> usize {
        self.regs.state.lock().tx.len()
    }

    /// How many characters have entered the receive FIFO since this
    /// object was built: compare two readings to tell that one arrived.
    #[must_use]
    pub fn received(&self) -> u64 {
        self.regs.state.lock().received
    }

    /// Whether the receive FIFO is below its `RXIFLSEL` level: where RTS
    /// flow control asserts `nUARTRTS` (the RP2350 datasheet's §12.1.4.1,
    /// reproducing the TRM: "asserted until the receive FIFO fills up to the
    /// watermark level").
    #[must_use]
    pub fn rx_below_trigger(&self) -> bool {
        let state = self.regs.state.lock();
        state.rx.len() < Registers::rx_trigger(&state)
    }

    /// Timed: 32 bit periods have passed with nothing received. `RTRIS`
    /// latches if the receive FIFO holds anything. Called with no lock held.
    pub fn raise_timeout(&self) {
        {
            let mut state = self.regs.state.lock();
            if state.rx.is_empty() {
                return;
            }
            state.ris |= INT_RT;
        }
        self.regs.refresh();
    }

    /// Whether the combined interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        let state = self.regs.state.lock();
        self.regs.raw(&state) & state.imsc != 0
    }

    /// Latch `bits` of `UARTRIS` — the sticky ones, as a wrapper that models
    /// a line this one does not (the modem inputs, say) raises them — and
    /// drive the interrupt output. Called with no lock held.
    pub fn raise(&self, bits: u32) {
        self.regs.state.lock().ris |= bits & INT_MASK & !(INT_RX | INT_TX | INT_RT);
        self.regs.refresh();
    }

    /// The receive line was held low for longer than a character: a break
    /// (`UARTDR.BE` in the register descriptions: "only one 0 character is
    /// loaded into the FIFO" — read here from the RP2350 datasheet's
    /// reproduction of them, §12.1.8). One zero character enters the receive
    /// FIFO with the break and framing errors set — a break has no stop bit
    /// either — and `BERIS` and `FERIS` latch. For a
    /// wrapper that knows what is on the receive pin; this model reads a
    /// character port and never sees one itself. Called with no lock held.
    pub fn receive_break(&self) {
        {
            let mut state = self.regs.state.lock();
            if !self.regs.accepting(&state) {
                return;
            }
            self.regs.receive(&mut state, 0);
            state.rsr |= RSR_FE | RSR_BE;
            state.ris |= INT_FE | INT_BE;
        }
        self.regs.refresh();
    }

    /// A character arrived on the receive pin itself — for a wrapper whose
    /// receiver decodes a waveform rather than reading a character port.
    /// `byte` enters the receive FIFO; `framing` says its stop bit was not
    /// a one and `parity` that its parity bit was wrong, each setting its
    /// `UARTRSR` bit and latching its interrupt (`FERIS`, `PERIS`). Nothing
    /// is received while `UARTCR.RXE` is clear — timed, the wrapper decides
    /// that, as a character that began while the receiver was enabled is
    /// received whole. Called with no lock held.
    pub fn receive_framed(&self, byte: u8, framing: bool, parity: bool) {
        {
            let mut state = self.regs.state.lock();
            if !self.regs.accepting(&state) {
                return;
            }
            self.regs.receive(&mut state, byte);
            if framing {
                state.rsr |= RSR_FE;
                state.ris |= INT_FE;
            }
            if parity {
                state.rsr |= RSR_PE;
                state.ris |= INT_PE;
            }
        }
        self.regs.refresh();
    }
}

impl Registers {
    #[inline]
    fn timed(&self) -> bool {
        self.timed.load(Ordering::Relaxed)
    }

    /// Whether a character handed in by a wrapper is received: untimed,
    /// while `RXE` is set; timed, always — the wrapper gates a character
    /// where it begins.
    fn accepting(&self, state: &State) -> bool {
        self.timed() || state.cr & CR_RXE != 0
    }

    /// Whether the receiver takes from the port: `RXE`, and timed `UARTEN`
    /// too, as the TRM gates it.
    fn listening(&self, state: &State) -> bool {
        let on = if self.timed() {
            CR_RXE | CR_UARTEN
        } else {
            CR_RXE
        };
        state.cr & on == on
    }

    /// The receive trigger level, in bytes, from `UARTIFLS` bits 5:3.
    ///
    /// The five encodings are 1/8, 1/4, 1/2, 3/4 and 7/8 of the FIFO; anything
    /// else is reserved and is read here as one half, which is the reset
    /// value.
    fn rx_trigger(state: &State) -> usize {
        let depth = state.depth();
        match (state.ifls >> 3) & 7 {
            0 => depth / 8,
            1 => depth / 4,
            3 => depth * 3 / 4,
            4 => depth * 7 / 8,
            _ => depth / 2,
        }
        .max(1)
    }

    /// The transmit trigger level, from `UARTIFLS` bits 2:0: the interrupt
    /// asserts when the FIFO has fallen *to or below* this many entries.
    fn tx_trigger(state: &State) -> usize {
        let depth = state.depth();
        match state.ifls & 7 {
            0 => depth / 8,
            1 => depth / 4,
            3 => depth * 3 / 4,
            4 => depth * 7 / 8,
            _ => depth / 2,
        }
    }

    /// `UARTRIS`: the sticky bits, plus the three the FIFO levels decide.
    ///
    /// `RXIS`, `TXIS` and `RTIS` are *not* latched on a PL011 — they follow the
    /// FIFO levels, and the driver clears them by moving bytes rather than by
    /// writing `UARTICR`. Modelling them as sticky is the classic way to get a
    /// console that prints one character and then stops.
    fn raw(&self, state: &State) -> u32 {
        let mut ris = state.ris;
        if self.timed() {
            // `RTRIS`, `RXRIS` and `TXRIS` are latched, by the wrapper's
            // timer and by the FIFOs' transitions: module docs.
            return ris;
        }
        if state.rx.len() >= Self::rx_trigger(state) {
            ris |= INT_RX;
        }
        if !state.rx.is_empty() {
            // The receive timeout: see the module docs for why zero bit
            // periods is the honest simplification.
            ris |= INT_RT;
        }
        if state.tx.len() <= Self::tx_trigger(state) {
            ris |= INT_TX;
        }
        ris
    }

    /// `UARTFR`.
    fn flags(state: &State) -> u32 {
        // `shifting` is only ever set timed.
        let depth = state.depth();
        let mut fr = 0;
        if state.rx.is_empty() {
            fr |= FR_RXFE;
        }
        if state.rx.len() >= depth {
            fr |= FR_RXFF;
        }
        if state.tx.is_empty() {
            fr |= FR_TXFE;
        }
        if !state.tx.is_empty() || state.shifting {
            // Untimed, something is still in the shift register as far as
            // the guest is concerned while the host has not taken it.
            fr |= FR_BUSY;
        }
        if state.tx.len() >= depth {
            fr |= FR_TXFF;
        }
        if state.cr & CR_LBE != 0 {
            // In loopback the modem control outputs appear as the status
            // inputs, which is what a driver's self-test checks.
            fr |= FR_CTS | FR_DSR | FR_DCD;
        }
        fr
    }

    /// Drive the interrupt line. Never called with the state lock held.
    fn drive(&self, asserted: bool) {
        let out = self.out.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(asserted));
        }
    }

    /// Recompute and drive the interrupt line from the current state.
    fn refresh(&self) {
        let asserted = {
            let state = self.state.lock();
            self.raw(&state) & state.imsc != 0
        };
        self.drive(asserted);
    }

    /// Push one received byte into the FIFO, or record an overrun. Timed,
    /// `RXRIS` latches when the character leaves the FIFO at or above its
    /// trigger level (module docs, "The timed transmitter").
    fn receive(&self, state: &mut State, byte: u8) {
        if state.rx.len() >= state.depth() {
            state.ris |= INT_OE;
            state.rsr |= 1 << 3;
            return;
        }
        state.rx.push_back(byte);
        state.received = state.received.wrapping_add(1);
        if self.timed() && state.rx.len() >= Self::rx_trigger(state) {
            state.ris |= INT_RX;
        }
    }

    /// Offer the transmit FIFO to the host, and fill the receive FIFO from it.
    ///
    /// In loopback the bytes never leave the chip at all, which is the point
    /// of the mode.
    fn pump(&self) {
        {
            let mut state = self.state.lock();
            while let Some(byte) = state.tx.front().copied() {
                if self.timed() {
                    // The wrapper's shift register takes them.
                    break;
                }
                if state.cr & CR_LBE != 0 {
                    state.tx.pop_front();
                    self.receive(&mut state, byte);
                    continue;
                }
                if !self.port.write_byte(byte) {
                    break;
                }
                state.tx.pop_front();
            }
            if state.cr & CR_LBE == 0 && self.listening(&state) {
                while state.rx.len() < state.depth() {
                    let Some(byte) = self.port.read_byte() else {
                        break;
                    };
                    self.receive(&mut state, byte);
                }
            }
        }
        self.refresh();
    }

    /// Read one register. `debug` suppresses every side effect.
    fn read_register(&self, offset: u64, debug: bool) -> u32 {
        // The identification registers first: they are constants and are read
        // before anything else exists, by a bus deciding whether to bind a
        // driver at all.
        if (0xfe0..0xff0).contains(&offset) {
            return u32::from(PERIPH_ID[((offset - 0xfe0) / 4) as usize]);
        }
        if (0xff0..0x1000).contains(&offset) {
            return u32::from(PCELL_ID[((offset - 0xff0) / 4) as usize]);
        }
        let mut state = self.state.lock();
        match offset {
            0x000 => {
                let errors = (state.rsr & 0xf) << 8;
                if debug {
                    // A debugger read must not pop the FIFO (`ROADMAP.md`
                    // §15, invariant 5).
                    return u32::from(state.rx.front().copied().unwrap_or(0)) | errors;
                }
                let byte = state.rx.pop_front().unwrap_or(0);
                if self.timed() {
                    if state.rx.is_empty() {
                        // "the FIFO becomes empty through reading all the
                        // data".
                        state.ris &= !INT_RT;
                    }
                    if state.rx.len() < Self::rx_trigger(&state) {
                        // "read data from the receive FIFO until it drops
                        // below the trigger level" (§12.1.6.2).
                        state.ris &= !INT_RX;
                    }
                }
                u32::from(byte) | errors
            }
            0x004 => state.rsr & 0xf,
            0x018 => Self::flags(&state),
            0x020 => state.ilpr,
            0x024 => state.ibrd,
            0x028 => state.fbrd,
            0x02c => state.lcr_h,
            0x030 => state.cr,
            0x034 => state.ifls,
            0x038 => state.imsc,
            0x03c => self.raw(&state) & INT_MASK,
            0x040 => self.raw(&state) & state.imsc & INT_MASK,
            0x048 => state.dmacr,
            // `UARTICR` is write-only, and every other offset in the window is
            // unimplemented. Both read as zero rather than faulting: a driver
            // that probes the window should find nothing there, not an abort.
            _ => 0,
        }
    }

    /// Write one register.
    fn write_register(&self, offset: u64, value: u32) {
        {
            let mut state = self.state.lock();
            match offset {
                0x000 => {
                    if state.tx.len() < state.depth() {
                        state.tx.push_back(value as u8);
                    }
                    if self.timed() {
                        // "To clear the transmit interrupt, write data to
                        // the transmit FIFO until it exceeds the trigger
                        // level" — with the FIFOs off, a single write.
                        let fen = state.lcr_h & LCRH_FEN != 0;
                        if !fen || state.tx.len() > Self::tx_trigger(&state) {
                            state.ris &= !INT_TX;
                        }
                    }
                    // Untimed, offered to the host at once rather than at
                    // the next scheduler tick, so a guest that writes a
                    // character and spins on TXFE makes progress inside one
                    // quantum.
                }
                // Any write to `UARTECR` clears the error flags.
                0x004 => state.rsr = 0,
                0x020 => state.ilpr = value & 0xff,
                0x024 => state.ibrd = value & 0xffff,
                0x028 => state.fbrd = value & 0x3f,
                0x02c => {
                    let was = state.lcr_h;
                    state.lcr_h = value & 0xff;
                    // Turning the FIFOs off empties them (TRM §3.3.7): a
                    // driver that switches mode expects to start clean.
                    if (was ^ state.lcr_h) & LCRH_FEN != 0 {
                        state.rx.clear();
                        state.tx.clear();
                    }
                }
                // Bits 6:3 are reserved and read as zero (TRM §3.3.8).
                0x030 => state.cr = value & 0xff87,
                0x034 => state.ifls = value & 0x3f,
                0x038 => state.imsc = value & INT_MASK,
                // Write ones to clear. Only the sticky bits can be cleared this
                // way; RXIS, TXIS and RTIS follow the FIFOs and come back
                // immediately, which is the architecture and not a bug.
                0x044 => state.ris &= !(value & INT_MASK),
                0x048 => state.dmacr = value & 7,
                _ => {}
            }
        }
        if offset == 0x000 && !self.timed() {
            // Outward, with the state lock released (`CLAUDE.md`, the
            // re-entrancy contract): offering the byte reaches the host.
            self.pump();
        } else {
            self.refresh();
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        // Registers are 32 bits wide; a driver that reads one with a halfword
        // access gets the half it asked for, which is what the AMBA bus does.
        let value = self.read_register(offset & !3, attrs.debug);
        let shift = (offset & 3) * 8;
        let bytes = (value >> shift).to_le_bytes();
        for (i, byte) in dst.iter_mut().enumerate() {
            *byte = bytes.get(i).copied().unwrap_or(0);
        }
        if !attrs.debug && offset & !3 == 0 {
            // Reading `UARTDR` is what clears `RXIS` and `RTIS`: on a PL011
            // those two follow the FIFO level rather than being latched, so
            // draining the FIFO *is* the acknowledgement and the line has to
            // move with it. A model that only refreshed on a write leaves a
            // handler that has read every byte still being interrupted. No
            // other read changes what the line should be.
            self.refresh();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write to `UARTDR` would put a character on the console
            // and to `UARTIMSC` would change when the guest is next
            // interrupted. Neither can be made harmless.
            return Err(BusError::BadAccess);
        }
        let mut value = 0u32;
        for (i, byte) in src.iter().enumerate().take(4) {
            value |= u32::from(*byte) << (i * 8);
        }
        self.write_register(offset & !3, value << ((offset & 3) * 8));
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // Byte, halfword and word accesses, naturally aligned. A driver
        // reaches `UARTDR` with a halfword access on some kernels and a word
        // access on others, and both are legal on an AMBA slave.
        AccessConstraints::IO
            .with_widths(Width::U8, Width::U32)
            .with_natural_alignment(true)
    }
}

impl DtSource for Registers {
    fn dt_spec(&self) -> NodeSpec {
        let mut spec = NodeSpec {
            kind: NodeKind::Pl011,
            name: "pl011",
            compatible: &["arm,pl011", "arm,primecell"],
            cells: alloc::vec::Vec::new(),
            strings: alloc::vec::Vec::new(),
            irq_wire: None,
        };
        spec.irq_wire = *self.irq_wire.lock();
        spec
    }
}

/// The `uart.pl011` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ARM PrimeCell PL011 UART with FIFOs, on a character port",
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
            summary: "what the device tree reports as UARTCLK, in Hz (default 24000000)",
        },
    ],
    construct: |props| Ok(Box::new(Pl011::new(props)?)),
};

impl Device for Pl011 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        super::dt::publish(
            ctx.hosts(),
            &self.region,
            Arc::downgrade(&self.regs) as alloc::sync::Weak<dyn DtSource>,
        )
    }

    fn reset(&self, _kind: ResetKind) {
        let mut state = self.regs.state.lock();
        *state = State::new(state.full);
        drop(state);
        self.regs.drive(false);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != "irq" {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("a PL011 drives one pin, `irq` — the combined UARTINTR"),
            });
        }
        *self.regs.irq_wire.lock() = Some(source.id());
        *self.regs.out.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == "irq" {
            self.regs.refresh();
        }
    }

    fn is_runnable(&self) -> bool {
        // Not because it executes anything, but because the receiver has to be
        // filled from the host and a refused transmission retried, and the
        // scheduler is the only thing allowed to decide when.
        true
    }

    fn run(&self, budget: Budget) -> Consumed {
        self.regs.pump();
        Consumed::new(budget.ticks)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.regs.state.lock();
        for fifo in [&state.rx, &state.tx] {
            w.write_seq_len(fifo.len() as u64)?;
            for byte in fifo {
                w.write_u8(*byte)?;
            }
        }
        for word in [
            state.rsr,
            state.ris,
            state.imsc,
            state.cr,
            state.lcr_h,
            state.ifls,
            state.ibrd,
            state.fbrd,
            state.ilpr,
            state.dmacr,
        ] {
            w.write_u32(word)?;
        }
        Ok(())
        // The port's queues are the host's state, not the machine's, and are
        // deliberately absent (`ROADMAP.md` §4.5).
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let full = self.regs.state.lock().full;
        let mut state = State::new(full);
        for which in 0..2 {
            let count = r.read_seq_len(1)? as usize;
            if count > full {
                return Err(Error::State(alloc::format!(
                    "snapshot has {count} byte(s) in a {full}-byte PL011 FIFO"
                )));
            }
            for _ in 0..count {
                let byte = r.read_u8()?;
                if which == 0 {
                    state.rx.push_back(byte);
                } else {
                    state.tx.push_back(byte);
                }
            }
        }
        state.rsr = r.read_u32()?;
        state.ris = r.read_u32()?;
        state.imsc = r.read_u32()?;
        state.cr = r.read_u32()?;
        state.lcr_h = r.read_u32()?;
        state.ifls = r.read_u32()?;
        state.ibrd = r.read_u32()?;
        state.fbrd = r.read_u32()?;
        state.ilpr = r.read_u32()?;
        state.dmacr = r.read_u32()?;
        *self.regs.state.lock() = state;
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Pl011 {}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pl011::new(props)?)))
}

/// What the validator should know about `uart.pl011`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("port", ValueKind::Str))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
        .region("")
        .region("regs")
        .port("irq", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireIdAllocator, WireSink};
    use crate::host::chardev::CharPort;

    fn wired() -> (Pl011, Arc<CharPort>) {
        let port = Arc::new(CharPort::new());
        let uart = Pl011::with_port(
            Arc::clone(&port) as Arc<dyn CharDevice>,
            "test".to_string(),
            DEFAULT_CLOCK_HZ,
        );
        (uart, port)
    }

    fn peek(u: &Pl011, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        u.regs
            .read(offset, &mut bytes, MemAttrs::DEFAULT)
            .expect("a word read is legal");
        u32::from_le_bytes(bytes)
    }

    fn poke(u: &Pl011, offset: u64, value: u32) {
        u.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write is legal");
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

    impl Probe {
        fn high(&self) -> bool {
            self.level.load(Ordering::Relaxed) != 0
        }
    }

    fn with_irq() -> (Pl011, Arc<CharPort>, Arc<Probe>) {
        let (uart, port) = wired();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        uart.connect("irq", WireSource::new(wire, id))
            .expect("a PL011 drives irq");
        (uart, port, probe)
    }

    #[test]
    fn the_reserved_bits_of_uartcr_read_zero() {
        let (uart, _port) = wired();
        poke(&uart, 0x030, 0xffff_ffff);
        assert_eq!(
            peek(&uart, 0x030),
            0xff87,
            "bits 6:3 are reserved (TRM §3.3.8)"
        );
    }

    #[test]
    fn a_written_byte_reaches_the_host() {
        let (uart, port) = wired();
        poke(&uart, 0x000, u32::from(b'A'));
        assert_eq!(port.drain(), b"A".to_vec());
        // And the transmit FIFO is empty again, which UARTFR must say.
        assert_ne!(peek(&uart, 0x018) & FR_TXFE, 0);
        assert_eq!(peek(&uart, 0x018) & FR_BUSY, 0);
    }

    #[test]
    fn a_host_byte_arrives_in_the_receive_fifo() {
        let (uart, port) = wired();
        poke(&uart, 0x02c, LCRH_FEN);
        port.feed(b"hi");
        assert_ne!(peek(&uart, 0x018) & FR_RXFE, 0, "nothing has been pumped");
        uart.pump();
        assert_eq!(peek(&uart, 0x018) & FR_RXFE, 0, "RXFE with two bytes in");
        assert_eq!(peek(&uart, 0x000) & 0xff, u32::from(b'h'));
        assert_eq!(peek(&uart, 0x000) & 0xff, u32::from(b'i'));
        assert_ne!(peek(&uart, 0x018) & FR_RXFE, 0, "the FIFO should be empty");
    }

    #[test]
    fn a_debug_read_of_the_data_register_does_not_pop_the_fifo() {
        // `ROADMAP.md` §15, invariant 5: a debugger's read must not be a
        // guest's read.
        let (uart, port) = wired();
        port.feed(b"x");
        uart.pump();
        let mut bytes = [0u8; 4];
        uart.regs
            .read(0x000, &mut bytes, MemAttrs::DEBUG)
            .expect("a debug read is legal");
        assert_eq!(bytes[0], b'x');
        assert_eq!(peek(&uart, 0x000) & 0xff, u32::from(b'x'), "still there");
    }

    #[test]
    fn a_debug_write_is_refused_rather_than_performed() {
        let (uart, port) = wired();
        assert!(
            uart.regs
                .write(0x000, &1u32.to_le_bytes(), MemAttrs::DEBUG)
                .is_err()
        );
        assert!(port.drain().is_empty(), "nothing may reach the console");
    }

    #[test]
    fn the_receive_interrupt_follows_the_fifo_rather_than_being_latched() {
        let (uart, port, probe) = with_irq();
        poke(&uart, 0x02c, LCRH_FEN);
        poke(&uart, 0x038, INT_RX | INT_RT);
        assert!(!probe.high());
        port.feed(b"a");
        uart.pump();
        // One byte is below the half-full trigger, so this is the *timeout*
        // interrupt and nothing else — the bit a naive model leaves out.
        assert!(probe.high(), "RTIS must assert with data in the FIFO");
        assert_eq!(peek(&uart, 0x03c) & INT_RX, 0, "not yet at the trigger");
        assert_ne!(peek(&uart, 0x03c) & INT_RT, 0);
        // Writing UARTICR does not clear it: the FIFO still has the byte.
        poke(&uart, 0x044, INT_MASK);
        assert!(probe.high(), "the byte is still in the FIFO");
        assert_eq!(peek(&uart, 0x000) & 0xff, u32::from(b'a'));
        assert!(!probe.high(), "draining the FIFO is what clears it");
    }

    #[test]
    fn timed_the_receive_interrupt_latches_at_its_level() {
        let (uart, _port, probe) = with_irq();
        uart.set_timed(true);
        uart.set_fifo_depth(FIFO_DEPTH_R1P5);
        poke(&uart, 0x02c, LCRH_FEN);
        // RXIFLSEL = 0b001: a quarter of 32, eight.
        poke(&uart, 0x034, 1 << 3);
        poke(&uart, 0x038, INT_RX);
        for byte in 0..7 {
            uart.receive_framed(byte, false, false);
        }
        assert!(!probe.high(), "seven is below the level");
        uart.receive_framed(7, false, false);
        assert!(probe.high(), "eight reaches it");
        // Cleared by hand, it stays clear with the FIFO standing at eight.
        poke(&uart, 0x044, INT_RX);
        assert!(!probe.high());
        uart.receive_framed(8, false, false);
        assert!(
            probe.high(),
            "a character at or above the level sets it again"
        );
        // Reading down below the level clears it.
        let _ = peek(&uart, 0x000);
        assert!(probe.high(), "eight left");
        let _ = peek(&uart, 0x000);
        assert!(!probe.high(), "seven");
    }

    #[test]
    fn the_masked_status_register_is_the_raw_one_and_the_mask() {
        let (uart, port) = wired();
        poke(&uart, 0x02c, LCRH_FEN);
        port.feed(b"a");
        uart.pump();
        assert_ne!(peek(&uart, 0x03c) & INT_RT, 0, "raw");
        assert_eq!(peek(&uart, 0x040) & INT_RT, 0, "masked off");
        poke(&uart, 0x038, INT_RT);
        assert_ne!(peek(&uart, 0x040) & INT_RT, 0, "masked in");
    }

    #[test]
    fn an_overrun_is_reported_and_cleared_through_the_error_registers() {
        // Loopback, because that is the only way this model can overrun at
        // all: bytes from the *host* stay in the character port until the
        // receive FIFO has room, which is back pressure rather than data loss
        // and is the same choice the transmit side makes. A byte the chip
        // generated itself has nowhere to wait.
        let (uart, _) = wired();
        poke(&uart, 0x02c, LCRH_FEN);
        poke(&uart, 0x030, CR_UARTEN | CR_TXE | CR_RXE | CR_LBE);
        for _ in 0..FIFO_DEPTH + 4 {
            poke(&uart, 0x000, u32::from(b'x'));
        }
        assert_ne!(peek(&uart, 0x03c) & INT_OE, 0, "the FIFO overflowed");
        assert_ne!(peek(&uart, 0x004) & 0x8, 0, "UARTRSR reports OE");
        poke(&uart, 0x004, 0);
        assert_eq!(peek(&uart, 0x004), 0, "any write to UARTECR clears it");
        poke(&uart, 0x044, INT_OE);
        assert_eq!(peek(&uart, 0x03c) & INT_OE, 0, "UARTICR clears the raw bit");
    }

    #[test]
    fn loopback_puts_a_transmitted_byte_in_this_chips_own_receiver() {
        let (uart, port) = wired();
        poke(&uart, 0x02c, LCRH_FEN);
        poke(&uart, 0x030, CR_UARTEN | CR_TXE | CR_RXE | CR_LBE);
        poke(&uart, 0x000, u32::from(b'L'));
        assert!(port.drain().is_empty(), "loopback must not reach the host");
        assert_eq!(peek(&uart, 0x000) & 0xff, u32::from(b'L'));
    }

    #[test]
    fn the_identification_registers_are_what_an_amba_bus_looks_for() {
        // A driver never binds without these, and the failure looks like a
        // console that is in the device tree and silent.
        let (uart, _) = wired();
        let mut periph = 0u32;
        for (i, at) in (0xfe0..0xff0).step_by(4).enumerate() {
            periph |= (peek(&uart, at) & 0xff) << (i * 8);
        }
        assert_eq!(periph, 0x0014_1011, "PL011, designer Arm, revision 2");
        let mut pcell = 0u32;
        for (i, at) in (0xff0..0x1000).step_by(4).enumerate() {
            pcell |= (peek(&uart, at) & 0xff) << (i * 8);
        }
        assert_eq!(pcell, 0xb105_f00d, "the PrimeCell constant");
    }

    /// A backend that refuses every byte until it is told not to — which is
    /// what a full pipe or an undrained terminal looks like to a device.
    #[derive(Debug, Default)]
    struct Blocked {
        open: AtomicU32,
        taken: Mutex<alloc::vec::Vec<u8>>,
    }

    impl CharDevice for Blocked {
        fn read(&self, _dst: &mut [u8]) -> usize {
            0
        }

        fn write(&self, src: &[u8]) -> usize {
            if self.open.load(Ordering::Relaxed) == 0 || src.is_empty() {
                return 0;
            }
            self.taken.lock().push(src[0]);
            1
        }

        fn writable(&self) -> bool {
            self.open.load(Ordering::Relaxed) != 0
        }
    }

    #[test]
    fn back_pressure_leaves_the_bytes_in_the_transmit_fifo() {
        // The point of modelling it at all: a guest that writes faster than
        // the host drains must *wait*, not have its output dropped.
        let host = Arc::new(Blocked::default());
        let uart = Pl011::with_port(
            Arc::clone(&host) as Arc<dyn CharDevice>,
            "test".to_string(),
            DEFAULT_CLOCK_HZ,
        );
        poke(&uart, 0x02c, LCRH_FEN);
        for byte in b"0123456789abcdefXY" {
            poke(&uart, 0x000, u32::from(*byte));
        }
        assert_ne!(peek(&uart, 0x018) & FR_TXFF, 0, "the FIFO must fill up");
        assert!(host.taken.lock().is_empty(), "the host took nothing");
        host.open.store(1, Ordering::Relaxed);
        uart.pump();
        assert_eq!(
            &*host.taken.lock(),
            b"0123456789abcdef",
            "sixteen fitted; the last two were refused at the FIFO, not lost by the host"
        );
        assert_ne!(peek(&uart, 0x018) & FR_TXFE, 0);
    }

    /// Everything `save` writes, as bytes — the state hash, in the only form
    /// this crate has one.
    fn snapshot(u: &Pl011) -> alloc::vec::Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("uart", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("uart", CLASS.name, CLASS.version).unwrap();
            u.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    }

    #[test]
    fn state_round_trips_to_an_identical_hash() {
        let (uart, port) = wired();
        poke(&uart, 0x02c, LCRH_FEN);
        poke(&uart, 0x038, INT_RX);
        poke(&uart, 0x024, 0x1234);
        port.feed(b"abc");
        uart.pump();
        let bytes = snapshot(&uart);

        let (restored, _other) = wired();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("uart", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        restored.load(&mut chunk.reader()).unwrap();

        assert_eq!(snapshot(&uart), snapshot(&restored), "the state hash");
        assert_eq!(peek(&restored, 0x024), 0x1234, "and the divisor came back");
        assert_eq!(
            peek(&restored, 0x000) & 0xff,
            u32::from(b'a'),
            "the FIFO too"
        );
    }
}
