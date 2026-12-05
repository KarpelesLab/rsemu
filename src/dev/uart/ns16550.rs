//! A National Semiconductor 16550 UART, on the character-device seam.
//!
//! # Sources
//!
//! * *PC16550D Universal Asynchronous Receiver/Transmitter with FIFOs* data
//!   sheet (National Semiconductor). The register table, the DLAB latch, the
//!   line- and modem-status bits, the FIFO control register and the interrupt
//!   identification priorities all come from it.
//! * `docs/devices/interrupts-timers.md`, and `docs/platforms/riscv-virt.md`,
//!   `docs/platforms/pc64.md` and `docs/platforms/q35.md` for the three boards
//!   that put one on a wire.
//!
//! # Why it is here and not under a board
//!
//! It used to live under `dev/riscv/`, because the `virt` board was the first
//! machine that wanted one, and its own docs said it would move to `dev/uart/`
//! the day a second board did. Three now do — `riscv-virt`, `pc64` and `q35` —
//! and a PC build that had to link a PLIC, a CLINT and virtio to get a serial
//! port contradicted the crate-shape rule (`CLAUDE.md`: a NES build links a
//! 6502 and nothing else). The class name never changed, so no machine file
//! did either.
//!
//! One thing a board *does* own is how it describes the chip to its guest, and
//! that is the `dev::riscv::dt::DtSource` impl below: a flattened device tree
//! is a RISC-V board's mechanism, so the impl is behind `dev-riscv` and a PC
//! build does not compile it. `dev::flash::cfi` publishes itself under exactly
//! the same condition and for the same reason.
//!
//! # The register file
//!
//! ```text
//!   0  RBR read / THR write   the byte itself;  DLL when LCR bit 7 is set
//!   1  IER                    interrupt enables; DLM when LCR bit 7 is set
//!   2  IIR read / FCR write   which interrupt, and FIFO control
//!   3  LCR                    word length, stop bits, parity, and DLAB
//!   4  MCR                    modem control, including loopback
//!   5  LSR                    data ready, transmitter empty, errors
//!   6  MSR                    modem status
//!   7  SCR                    a scratch byte, which is how software finds the chip
//! ```
//!
//! Only three address lines are decoded, so the eight registers repeat through
//! whatever window a machine file gives them — which is what lets the
//! conventional 256-byte aperture work without eight mirrors.
//!
//! # Transmission, and why back pressure is modelled
//!
//! A write to `THR` is offered to the [`CharDevice`] immediately. If the host
//! will not take it — a full pipe, a terminal that is not being drained — the
//! byte stays in the holding register, `THRE` reads clear, and the guest waits
//! exactly as it would on real hardware. Dropping the byte instead would make
//! the emulated machine faster than any real one and lose output under load.
//!
//! # The timed transmitter, for a wrapper that keeps time
//!
//! `uart.ns16550` itself has no notion of a bit clock: the character rate is
//! whatever its clock domain says. A class that puts this chip inside a SoC
//! and wants line-rate behaviour — `k210.uart`, a DesignWare `DW_apb_uart` —
//! keeps the time itself and switches the register file into its **timed**
//! mode ([`Uart16550::set_timed`]), exactly as `rp.uart` does with the PL011.
//! Timed, the chip has what the data sheet describes and the untimed model
//! folds away:
//!
//! * a **transmit FIFO** of [`FIFO_DEPTH`] (one holding register with the
//!   FIFOs off) that the wrapper drains a character at a time into the
//!   shift register ([`Uart16550::tx_pop`], [`Uart16550::tx_done`]). `THRE`
//!   is the FIFO empty, `TEMT` the FIFO and the shift register empty, and the
//!   transmitter-empty interrupt latches when the FIFO empties;
//! * the **receiver trigger level** of `FCR` bits 7:6 (1, 4, 8 or 14 bytes):
//!   received-data-available is raised at the level, not at the first byte,
//!   and the **character timeout** (`IIR` = `0xc`, PC16550D table 4) is what
//!   reports fewer — raised by the wrapper after four character times
//!   without input or a read ([`Uart16550::raise_timeout`]). Changing
//!   `FCR.FIFOE` clears both FIFOs.
//!
//! With the DesignWare extensions on as well (`set_timed(true, true)`) the
//! register file is the `DW_apb_uart`'s view of the same registers (Synopsys
//! DW_apb_uart databook, "Programmable THRE Interrupt"): `IER` bit 7, `PTIME`,
//! with the FIFOs enabled turns `LSR.THRE` into *transmit FIFO full* and
//! makes the transmitter-empty interrupt latch when the FIFO falls to the
//! `FCR.TET` threshold (empty, 2, a quarter, half) rather than to empty, and
//! clear when writes take it above. The DesignWare-only registers (`USR`,
//! `TFL`, `RFL`, the shadows, `DLF`, ...) are the wrapper's; it reaches the
//! state they reflect through this type's accessors.
//!
//! An untimed `uart.ns16550` is exactly as described above, and its snapshot
//! is unchanged.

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
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireSource};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "uart.ns16550";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block answers.
///
/// The chip decodes three address lines; the other five are ignored, so the
/// eight registers repeat sixteen times through this window. 256 bytes is what
/// RISC-V boards conventionally give it.
pub const REGISTER_WINDOW_LEN: u64 = 0x100;

/// How deep the receive FIFO is on a 16550 (data sheet: 16 bytes each way).
pub const FIFO_DEPTH: usize = 16;

/// The character port a machine file gets if it names none.
const DEFAULT_PORT: &str = "console";

/// The reference clock the device tree reports, in hertz.
///
/// 1.8432 MHz is the classic UART crystal; boards that quote 3.6864 MHz are
/// running it at twice that. Only the device tree ever looks at this — nothing
/// here divides by it, because the character rate is the device's clock domain
/// and the machine file sets that.
const DEFAULT_FREQUENCY_HZ: u32 = 3_686_400;

// -- LSR (offset 5) ---------------------------------------------------------

/// Data ready: the receiver holding register or FIFO is not empty.
const LSR_DR: u8 = 0x01;
/// Overrun: a byte arrived with the FIFO full and was lost.
const LSR_OE: u8 = 0x02;
/// Transmitter holding register empty.
const LSR_THRE: u8 = 0x20;
/// Transmitter empty: holding register *and* shift register.
const LSR_TEMT: u8 = 0x40;

// -- IER (offset 1) ---------------------------------------------------------

/// Enable the received-data-available interrupt.
const IER_ERBFI: u8 = 0x01;
/// Enable the transmitter-holding-register-empty interrupt.
const IER_ETBEI: u8 = 0x02;
/// Enable the receiver-line-status interrupt.
const IER_ELSI: u8 = 0x04;
/// The four bits an IER write may set; the top nibble is reserved.
const IER_MASK: u8 = 0x0f;
/// `PTIME`, the DesignWare programmable THRE interrupt mode (IER bit 7).
pub const IER_PTIME: u8 = 0x80;

// -- FCR (offset 2, write) ---------------------------------------------------

/// FIFO enable.
pub const FCR_FIFOE: u8 = 0x01;

// -- IIR (offset 2) ---------------------------------------------------------

/// No interrupt pending. Bit 0 is *set* when there is nothing to report,
/// which catches every reader out once.
const IIR_NONE: u8 = 0x01;
/// Receiver line status — the highest priority.
const IIR_RLS: u8 = 0x06;
/// Received data available.
const IIR_RDA: u8 = 0x04;
/// Transmitter holding register empty.
const IIR_THRE: u8 = 0x02;
/// Character timeout: bytes below the trigger level, and four character
/// times without input or a read (PC16550D table 4). Timed only.
pub const IIR_CTI: u8 = 0x0c;
/// Both top bits set while the FIFOs are enabled, which is how software tells
/// a 16550A from a 16450.
const IIR_FIFO_ENABLED: u8 = 0xc0;

// -- LCR (offset 3) and MCR (offset 4) --------------------------------------

/// Divisor latch access bit: makes offsets 0 and 1 the baud rate divisor.
const LCR_DLAB: u8 = 0x80;
/// Loopback: the transmitter is wired to the receiver and the modem control
/// outputs to the modem status inputs.
const MCR_LOOP: u8 = 0x10;
/// `OUT2`, which on a PC gates the interrupt onto the bus. Software sets it
/// and would be baffled to read it back clear.
const MCR_MASK: u8 = 0x1f;

/// Everything the guest can see or change.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
struct State {
    /// Received bytes waiting to be read.
    rx: VecDeque<u8>,
    /// Untimed: the byte the transmitter is holding because the host would
    /// not take it — never more than one. Timed: the transmit FIFO.
    tx: VecDeque<u8>,
    /// Timed: a character is in the shift register.
    shifting: bool,
    /// Timed: the character timeout is pending (`IIR` = `0xc`).
    timeout: bool,
    ier: u8,
    lcr: u8,
    mcr: u8,
    fcr: u8,
    scr: u8,
    /// The baud rate divisor. Nothing divides by it — the character rate is
    /// this device's clock domain — but software writes it and reads it back.
    divisor: u16,
    /// Sticky line-status bits, cleared by reading LSR.
    errors: u8,
    /// The transmitter-empty interrupt is latched: set when the holding
    /// register empties or when the enable is turned on with it already empty,
    /// cleared by reading IIR or writing THR (data sheet, table 3).
    thre_latch: bool,
}

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// The timed transmitter (module docs). Configuration, set once before
    /// use, not state.
    timed: AtomicBool,
    /// The DesignWare `DW_apb_uart` view of the registers, with `timed`.
    designware: AtomicBool,
    /// The interrupt output, at [`LockRank::LEAF`] so it can be taken with
    /// nothing else held.
    out: Mutex<Option<WireSource>>,
    port: Arc<dyn CharDevice>,
    /// The name the port was opened under, for `Debug` and diagnostics.
    port_name: String,
    frequency_hz: u32,
    /// The net the interrupt pin drives, so a board that describes itself to
    /// its guest can look the number up in its interrupt controller's pin
    /// table rather than have it written down twice. Read by
    /// [`Uart16550::irq_wire`] and by the device-tree impl below.
    irq_wire: Mutex<Option<crate::core::wire::WireId>>,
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

/// A 16550 UART.
#[derive(Debug)]
pub struct Uart16550 {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Uart16550 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind, or if one this
    /// class does not know was given.
    pub fn new(props: &Props) -> Result<Uart16550> {
        let mut r = props.reader();
        let port_name = r.or("port", String::from(DEFAULT_PORT))?;
        let frequency = r.or_range(
            "frequency",
            u64::from(DEFAULT_FREQUENCY_HZ),
            1..=u64::from(u32::MAX),
        )?;
        r.finish()?;
        Ok(Uart16550::with_port(
            ports::attach(props, &port_name)?,
            port_name,
            frequency as u32,
        ))
    }

    /// Build one against a character device the caller already has.
    #[must_use]
    pub fn with_port(port: Arc<dyn CharDevice>, port_name: String, frequency_hz: u32) -> Uart16550 {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            timed: AtomicBool::new(false),
            designware: AtomicBool::new(false),
            out: Mutex::with_rank(LockRank::LEAF, None),
            port,
            port_name,
            frequency_hz,
            irq_wire: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region: RegionRef = Arc::new(Region::io(
            "uart.ns16550",
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Uart16550 { regs, region }
    }

    /// The name of the character port this device is attached to.
    #[must_use]
    pub fn port_name(&self) -> &str {
        &self.regs.port_name
    }

    /// The reference clock a board reports to its guest, in hertz.
    #[must_use]
    pub fn frequency_hz(&self) -> u32 {
        self.regs.frequency_hz
    }

    /// The net the interrupt pin drives, or `None` until a board wires it.
    ///
    /// A board that describes its own interrupt routing to its guest — a
    /// device tree, an ACPI table — needs to know which net this chip is on so
    /// that it can look the number up in the controller the net reaches,
    /// rather than have the number written down a second time next to the
    /// wire. That is the whole reason the identity is kept.
    #[must_use]
    pub fn irq_wire(&self) -> Option<crate::core::wire::WireId> {
        *self.regs.irq_wire.lock()
    }

    /// Move bytes between the chip and the host: fill the receive FIFO, and
    /// retry a transmission the host refused.
    ///
    /// This is what [`Device::run`] does; a test that is not running a
    /// scheduler calls it directly.
    pub fn pump(&self) {
        self.regs.pump();
    }

    /// Whether the interrupt output is currently asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        let state = self.regs.state.lock();
        self.regs.interrupt(&state) != IIR_NONE
    }
}

impl Registers {
    fn timed(&self) -> bool {
        self.timed.load(Ordering::Relaxed)
    }

    fn designware(&self) -> bool {
        self.designware.load(Ordering::Relaxed)
    }

    /// The `DW_apb_uart`'s programmable THRE mode: `IER.PTIME` with the
    /// FIFOs enabled (module docs).
    fn ptime(&self, state: &State) -> bool {
        self.designware() && state.ier & IER_PTIME != 0 && state.fcr & FCR_FIFOE != 0
    }

    /// How many characters each FIFO holds: one with the FIFOs off, timed.
    fn depth(&self, state: &State) -> usize {
        if self.timed() && state.fcr & FCR_FIFOE == 0 {
            1
        } else {
            FIFO_DEPTH
        }
    }

    /// The receiver trigger level of `FCR` bits 7:6 (PC16550D table 4), and
    /// one with the FIFOs off.
    fn rx_trigger(state: &State) -> usize {
        if state.fcr & FCR_FIFOE == 0 {
            return 1;
        }
        match state.fcr >> 6 {
            0 => 1,
            1 => 4,
            2 => 8,
            _ => 14,
        }
    }

    /// The transmit-empty threshold of `FCR` bits 5:4 (`TET`) under
    /// programmable THRE: empty, two, a quarter, half.
    fn tx_threshold(state: &State) -> usize {
        match (state.fcr >> 4) & 3 {
            0 => 0,
            1 => 2,
            2 => FIFO_DEPTH / 4,
            _ => FIFO_DEPTH / 2,
        }
    }

    /// Which interrupt is being reported, in IIR's encoding.
    ///
    /// The priorities are the data sheet's: line status, then received data
    /// (and, timed, the character timeout beside it), then transmitter
    /// empty. Modem status is not modelled — nothing on these boards has a
    /// modem.
    fn interrupt(&self, state: &State) -> u8 {
        if state.ier & IER_ELSI != 0 && state.errors != 0 {
            return IIR_RLS;
        }
        if state.ier & IER_ERBFI != 0 {
            if !self.timed() {
                if !state.rx.is_empty() {
                    return IIR_RDA;
                }
            } else if state.rx.len() >= Self::rx_trigger(state) {
                return IIR_RDA;
            } else if state.timeout && !state.rx.is_empty() {
                return IIR_CTI;
            }
        }
        if state.ier & IER_ETBEI != 0 && state.thre_latch {
            return IIR_THRE;
        }
        IIR_NONE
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
            self.interrupt(&state) != IIR_NONE
        };
        self.drive(asserted);
    }

    /// Untimed: offer the holding byte to the host, reporting whether it
    /// went.
    ///
    /// In loopback the byte never reaches the host at all: it arrives in this
    /// chip's own receiver, which is what the mode is for and what a driver's
    /// self-test depends on.
    fn flush_tx(&self, state: &mut State) -> bool {
        if self.timed() {
            // The wrapper's transmitter takes the FIFO, on its own time.
            return false;
        }
        let Some(&byte) = state.tx.front() else {
            return false;
        };
        if state.mcr & MCR_LOOP != 0 {
            state.tx.clear();
            self.receive(state, byte);
            state.thre_latch = true;
            return true;
        }
        if !self.port.write_byte(byte) {
            return false;
        }
        state.tx.clear();
        state.thre_latch = true;
        true
    }

    /// Push one received byte into the FIFO, or record an overrun.
    fn receive(&self, state: &mut State, byte: u8) {
        if state.rx.len() >= self.depth(state) {
            state.errors |= LSR_OE;
            return;
        }
        state.rx.push_back(byte);
        // A character in restarts the timeout's count.
        state.timeout = false;
    }

    /// Fill the receive FIFO from the host and retry a refused transmission.
    /// Untimed only: timed, the wrapper is the host's end of the line.
    fn pump(&self) {
        if self.timed() {
            return;
        }
        {
            let mut state = self.state.lock();
            self.flush_tx(&mut state);
            if state.mcr & MCR_LOOP == 0 {
                while state.rx.len() < FIFO_DEPTH {
                    let Some(byte) = self.port.read_byte() else {
                        break;
                    };
                    state.rx.push_back(byte);
                }
            }
        }
        self.refresh();
    }

    /// The line status register, as a read would produce it.
    fn lsr(&self, state: &State) -> u8 {
        let mut lsr = state.errors;
        if !state.rx.is_empty() {
            lsr |= LSR_DR;
        }
        if self.ptime(state) {
            // DW_apb_uart, programmable THRE: bit 5 is "transmit FIFO full".
            if state.tx.len() >= FIFO_DEPTH {
                lsr |= LSR_THRE;
            }
        } else if state.tx.is_empty() {
            lsr |= LSR_THRE;
        }
        if state.tx.is_empty() && !state.shifting {
            // Untimed, nothing held is nothing shifting: that model's
            // transmitter is either empty or blocked.
            lsr |= LSR_TEMT;
        }
        lsr
    }

    /// Read the receive buffer: pop a byte, or peek for a debugger.
    fn read_rbr(state: &mut State, debug: bool) -> u8 {
        if debug {
            return state.rx.front().copied().unwrap_or(0);
        }
        // A read restarts the timeout's count, and clears it.
        state.timeout = false;
        state.rx.pop_front().unwrap_or(0)
    }

    /// Write the transmit holding register (or, timed, the FIFO).
    fn write_thr(&self, state: &mut State, value: u8) {
        if !self.timed() {
            // Writing THR while it is full overwrites the holding register
            // and loses a byte, as real hardware does: there is nowhere else
            // for it to go.
            state.tx.clear();
            state.tx.push_back(value);
            self.flush_tx(state);
            // A write clears the latch whether or not the byte went: the
            // interrupt said "give me a byte" and it has one.
            state.thre_latch = state.tx.is_empty();
            return;
        }
        if state.tx.len() < self.depth(state) {
            state.tx.push_back(value);
        } else if state.fcr & FCR_FIFOE == 0 {
            // A full holding register is overwritten; a full FIFO drops the
            // byte.
            state.tx.clear();
            state.tx.push_back(value);
        }
        if !self.ptime(state) || state.tx.len() > Self::tx_threshold(state) {
            state.thre_latch = false;
        }
    }

    /// Read one register. `debug` suppresses every side effect.
    fn read_register(&self, index: u8, debug: bool) -> u8 {
        let mut state = self.state.lock();
        let dlab = state.lcr & LCR_DLAB != 0;
        match index {
            0 if dlab => state.divisor as u8,
            0 => Self::read_rbr(&mut state, debug),
            1 if dlab => (state.divisor >> 8) as u8,
            1 => state.ier,
            2 => {
                let iir = self.interrupt(&state);
                if !debug && iir == IIR_THRE {
                    // Reading IIR clears a transmitter-empty interrupt, which
                    // is the one case where the read is the acknowledgement.
                    state.thre_latch = false;
                }
                let fifo = if state.fcr & 1 != 0 {
                    IIR_FIFO_ENABLED
                } else {
                    0
                };
                iir | fifo
            }
            3 => state.lcr,
            4 => state.mcr,
            5 => {
                let lsr = self.lsr(&state);
                if !debug {
                    // The sticky error bits are cleared by the read.
                    state.errors = 0;
                }
                lsr
            }
            // No modem is attached. In loopback the modem control outputs
            // appear as the status inputs, which is what a driver's loopback
            // test checks. The pairing is the data sheet's (PC16550D §8.6.8)
            // and it is not bit-for-bit: "Bit 4: This bit is the complement of
            // the Clear to Send (CTS) input. If bit 4 (loop) of the MCR is set
            // to a 1, this bit is equivalent to RTS in the MCR. Bit 5: [...]
            // equivalent to DTR in the MCR. Bit 6: [...] equivalent to OUT 1
            // in the MCR. Bit 7: [...] equivalent to OUT 2 in the MCR." RTS is
            // MCR bit 1 and DTR is MCR bit 0, so the low pair crosses over.
            6 => {
                if state.mcr & MCR_LOOP != 0 {
                    let mcr = state.mcr;
                    (mcr & 0x02) << 3 | (mcr & 0x01) << 5 | (mcr & 0x04) << 4 | (mcr & 0x08) << 4
                } else {
                    0
                }
            }
            _ => state.scr,
        }
    }

    /// Write one register.
    fn write_register(&self, index: u8, value: u8) {
        {
            let mut state = self.state.lock();
            let dlab = state.lcr & LCR_DLAB != 0;
            match index {
                0 if dlab => state.divisor = (state.divisor & 0xff00) | u16::from(value),
                0 => self.write_thr(&mut state, value),
                1 if dlab => {
                    state.divisor = (state.divisor & 0x00ff) | (u16::from(value) << 8);
                }
                1 => {
                    let was = state.ier;
                    let mask = if self.designware() {
                        IER_MASK | IER_PTIME
                    } else {
                        IER_MASK
                    };
                    state.ier = value & mask;
                    // Enabling the transmit interrupt with the holding register
                    // already empty raises one immediately — which is how a
                    // driver starts a transmission at all. Under programmable
                    // THRE, "empty" is "at or below the threshold".
                    let empty = if self.ptime(&state) {
                        state.tx.len() <= Self::tx_threshold(&state)
                    } else {
                        state.tx.is_empty()
                    };
                    if state.ier & IER_ETBEI != 0 && was & IER_ETBEI == 0 && empty {
                        state.thre_latch = true;
                    }
                }
                2 => self.write_fcr(&mut state, value),
                3 => state.lcr = value,
                4 => {
                    state.mcr = value & MCR_MASK;
                    // Leaving loopback with a byte still held: it goes to the
                    // host now, as the pin is connected again.
                    self.flush_tx(&mut state);
                }
                // LSR and MSR are read-only status. A write is swallowed.
                5 | 6 => {}
                _ => state.scr = value,
            }
        }
        self.refresh();
    }

    /// Write FCR, with its two self-clearing FIFO resets.
    fn write_fcr(&self, state: &mut State, value: u8) {
        let was = state.fcr;
        state.fcr = value;
        // Timed, changing FCR.FIFOE clears both FIFOs (PC16550D, FCR bit 0).
        let toggled = self.timed() && (was ^ value) & FCR_FIFOE != 0;
        // Bits 1 and 2 clear the receive and transmit FIFOs.
        if value & 0x02 != 0 || toggled {
            state.rx.clear();
            state.timeout = false;
        }
        if value & 0x04 != 0 || toggled {
            state.tx.clear();
            state.thre_latch = true;
        }
    }
}

/// What a wrapper that keeps the time reads of the chip (module docs, "The
/// timed transmitter").
#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Levels {
    /// Characters in the transmit FIFO (the holding register, FIFOs off).
    pub tx: usize,
    /// Characters in the receive FIFO.
    pub rx: usize,
    /// A character is in the shift register.
    pub shifting: bool,
    /// The character timeout is pending.
    pub timeout: bool,
    /// How many characters each FIFO holds as configured.
    pub depth: usize,
    /// `LCR`, `MCR`, `FCR` (write-only on the bus, stored here) and the
    /// 16-bit divisor latch.
    pub lcr: u8,
    /// `MCR`.
    pub mcr: u8,
    /// `FCR`.
    pub fcr: u8,
    /// `DLL` and `DLH`.
    pub divisor: u16,
    /// The receiver trigger level, in characters.
    pub rx_trigger: usize,
    /// The programmable THRE threshold, in characters.
    pub tx_threshold: usize,
    /// `IER`.
    pub ier: u8,
}

impl Uart16550 {
    /// Put the register file in its timed mode, and with `designware` the
    /// `DW_apb_uart`'s view of it (module docs). Configuration: set once,
    /// before use.
    #[doc(hidden)]
    pub fn set_timed(&self, timed: bool, designware: bool) {
        self.regs.timed.store(timed, Ordering::Relaxed);
        self.regs
            .designware
            .store(timed && designware, Ordering::Relaxed);
    }

    /// Timed: take the next character from the transmit FIFO into the shift
    /// register, latching the transmitter-empty interrupt if that empties
    /// the FIFO (or, under programmable THRE, takes it to the threshold).
    /// Does not drive `irq`: call [`Uart16550::refresh_irq`] after.
    #[doc(hidden)]
    pub fn tx_pop(&self) -> Option<u8> {
        let mut state = self.regs.state.lock();
        let byte = state.tx.pop_front()?;
        state.shifting = true;
        let after = state.tx.len();
        // The level, crossed on the way down: one more was above it.
        let level = if self.regs.ptime(&state) {
            Registers::tx_threshold(&state)
        } else {
            0
        };
        if after == level {
            state.thre_latch = true;
        }
        Some(byte)
    }

    /// Timed: the character in the shift register has gone.
    #[doc(hidden)]
    pub fn tx_done(&self) {
        self.regs.state.lock().shifting = false;
    }

    /// Timed: a character arrives at the receiver — from the host's end of
    /// the line, or from the transmitter in loopback. An overrun if the
    /// FIFO is full. Does not drive `irq`.
    #[doc(hidden)]
    pub fn receive_byte(&self, byte: u8) {
        let mut state = self.regs.state.lock();
        self.regs.receive(&mut state, byte);
    }

    /// Timed: four character times have passed with characters in the
    /// receive FIFO and none in or out. Does not drive `irq`.
    #[doc(hidden)]
    pub fn raise_timeout(&self) {
        let mut state = self.regs.state.lock();
        if !state.rx.is_empty() {
            state.timeout = true;
        }
    }

    /// Recompute and drive `irq`. Called with no lock held.
    #[doc(hidden)]
    pub fn refresh_irq(&self) {
        self.regs.refresh();
    }

    /// What the wrapper needs to know of the chip.
    #[doc(hidden)]
    #[must_use]
    pub fn levels(&self) -> Levels {
        let state = self.regs.state.lock();
        Levels {
            tx: state.tx.len(),
            rx: state.rx.len(),
            shifting: state.shifting,
            timeout: state.timeout,
            depth: self.regs.depth(&state),
            lcr: state.lcr,
            mcr: state.mcr,
            fcr: state.fcr,
            divisor: state.divisor,
            rx_trigger: Registers::rx_trigger(&state),
            tx_threshold: Registers::tx_threshold(&state),
            ier: state.ier,
        }
    }

    /// The register at `index` (0 to 7), as the bus would read or write it,
    /// for a wrapper that decodes its own addresses. A read with `debug`
    /// has no side effect; a write drives `irq`.
    #[doc(hidden)]
    pub fn read_index(&self, index: u8, debug: bool) -> u8 {
        let value = self.regs.read_register(index & 7, debug);
        if !debug {
            self.regs.refresh();
        }
        value
    }

    /// See [`Uart16550::read_index`].
    #[doc(hidden)]
    pub fn write_index(&self, index: u8, value: u8) {
        self.regs.write_register(index & 7, value);
    }

    /// `RBR` whatever `LCR.DLAB` says: the DesignWare shadow `SRBR`.
    #[doc(hidden)]
    pub fn read_rbr(&self, debug: bool) -> u8 {
        let value = Registers::read_rbr(&mut self.regs.state.lock(), debug);
        if !debug {
            self.regs.refresh();
        }
        value
    }

    /// `THR` whatever `LCR.DLAB` says: the DesignWare shadow `STHR`.
    #[doc(hidden)]
    pub fn write_thr(&self, value: u8) {
        {
            let mut state = self.regs.state.lock();
            self.regs.write_thr(&mut state, value);
        }
        self.regs.refresh();
    }

    /// Replace the bits of `FCR`, `MCR` and `LCR` under each mask, without
    /// the side effects a bus write has — what the DesignWare shadow
    /// registers (`SRT`, `STET`, `SDMAM`, `SRTS`, `SBCR`) do. `SFE` is a
    /// real `FIFOE` change and goes through [`Uart16550::write_fcr_fifoe`].
    #[doc(hidden)]
    pub fn set_fields(&self, fcr: (u8, u8), mcr: (u8, u8), lcr: (u8, u8)) {
        {
            let mut state = self.regs.state.lock();
            state.fcr = (state.fcr & !fcr.0) | (fcr.1 & fcr.0);
            state.mcr = (state.mcr & !mcr.0) | (mcr.1 & mcr.0 & MCR_MASK);
            state.lcr = (state.lcr & !lcr.0) | (lcr.1 & lcr.0);
        }
        self.regs.refresh();
    }

    /// Set or clear `FCR.FIFOE` as an `FCR` write would, FIFO resets
    /// included, keeping the other fields.
    #[doc(hidden)]
    pub fn write_fcr_fifoe(&self, on: bool) {
        {
            let mut state = self.regs.state.lock();
            let value = (state.fcr & !(FCR_FIFOE | 0x06)) | u8::from(on);
            self.regs.write_fcr(&mut state, value);
        }
        self.regs.refresh();
    }

    /// Empty the receive FIFO, the transmit FIFO or both (the DesignWare
    /// `SRR.RFR`/`XFR`), or with `all` put every register back to its reset
    /// value (`SRR.UR`). Drives `irq`.
    #[doc(hidden)]
    pub fn soft_reset(&self, all: bool, rx: bool, tx: bool) {
        {
            let mut state = self.regs.state.lock();
            if all {
                *state = State::default();
            }
            if rx {
                state.rx.clear();
                state.timeout = false;
            }
            if tx {
                state.tx.clear();
                state.thre_latch = true;
            }
        }
        self.regs.refresh();
    }

    /// Write the whole state, FIFOs and all, for a wrapper's snapshot.
    ///
    /// # Errors
    ///
    /// As the writer's.
    #[doc(hidden)]
    pub fn save_timed(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.regs.state.lock().clone();
        for fifo in [&state.rx, &state.tx] {
            w.write_seq_len(fifo.len() as u64)?;
            for byte in fifo {
                w.write_u8(*byte)?;
            }
        }
        for byte in [
            state.ier,
            state.lcr,
            state.mcr,
            state.fcr,
            state.scr,
            state.errors,
        ] {
            w.write_u8(byte)?;
        }
        w.write_u16(state.divisor)?;
        w.write_bool(state.thre_latch)?;
        w.write_bool(state.shifting)?;
        w.write_bool(state.timeout)
    }

    /// Read what [`Uart16550::save_timed`] wrote. Does not drive `irq`.
    ///
    /// # Errors
    ///
    /// [`Error::State`] for a FIFO deeper than the chip's.
    #[doc(hidden)]
    pub fn load_timed(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::default();
        for fifo in [&mut state.rx, &mut state.tx] {
            let count = r.read_seq_len(1)? as usize;
            if count > FIFO_DEPTH {
                return Err(Error::State(alloc::format!(
                    "snapshot has {count} byte(s) in a {FIFO_DEPTH}-byte FIFO"
                )));
            }
            for _ in 0..count {
                fifo.push_back(r.read_u8()?);
            }
        }
        state.ier = r.read_u8()?;
        state.lcr = r.read_u8()?;
        state.mcr = r.read_u8()? & MCR_MASK;
        state.fcr = r.read_u8()?;
        state.scr = r.read_u8()?;
        state.errors = r.read_u8()?;
        state.divisor = r.read_u16()?;
        state.thre_latch = r.read_bool()?;
        state.shifting = r.read_bool()?;
        state.timeout = r.read_bool()?;
        *self.regs.state.lock() = state;
        Ok(())
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [byte] = dst else {
            return Err(BusError::BadAccess);
        };
        *byte = self.read_register((offset & 7) as u8, attrs.debug);
        if !attrs.debug {
            self.refresh();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [value] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to THR would put a character on the console and to
            // IER would change when the guest is next interrupted. Neither can
            // be made harmless (`ROADMAP.md` §15, invariant 5).
            return Err(BusError::BadAccess);
        }
        self.write_register((offset & 7) as u8, *value);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // An 8-bit part on an 8-bit bus. A 32-bit read of the register file is
        // not a thing that happens, and accepting one would invent an order.
        AccessConstraints::word(Width::U8, Endian::Little)
    }
}

/// How a board that generates a flattened device tree describes this chip.
///
/// Behind `dev-riscv` because the generator is: a device tree is what a RISC-V
/// board hands its guest, and a PC finds its serial port from an ACPI table or
/// from the port number every PC has always used. `dev::flash::cfi` publishes
/// itself under the same condition, for the same reason, and both blocks go
/// away when `RealizeCtx` carries the machine graph (`ROADMAP.md` §4.4).
#[cfg(feature = "dev-riscv")]
impl crate::dev::riscv::dt::DtSource for Registers {
    fn dt_spec(&self) -> crate::dev::riscv::dt::NodeSpec {
        let mut spec = crate::dev::riscv::dt::NodeSpec::peripheral("serial", &["ns16550a"])
            .with_cells("clock-frequency", alloc::vec![self.frequency_hz])
            // Spelled out rather than left to the binding's defaults: this
            // board decodes three address lines and puts the registers one
            // byte apart, and a guest that assumed otherwise would find the
            // scratch register where the line status is.
            .with_cells("reg-shift", alloc::vec![0])
            .with_cells("reg-io-width", alloc::vec![1]);
        spec.irq_wire = *self.irq_wire.lock();
        spec
    }
}

/// The `uart.ns16550` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "16550 UART with FIFOs, on a character port",
    properties: &[
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "the character port to attach to, by name (default \"console\")",
        },
        PropertySpec {
            name: "frequency",
            kind: ValueKind::Uint,
            required: false,
            summary: "the reference clock the device tree reports, in Hz (default 3686400)",
        },
    ],
    construct: |props| Ok(Box::new(Uart16550::new(props)?)),
};

impl Device for Uart16550 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    #[cfg_attr(not(feature = "dev-riscv"), expect(unused_variables))]
    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // What this region is, for a board whose guest is handed a device
        // tree. Conditional rather than unconditional because the generator is
        // a RISC-V board's, not this chip's — see the impl above.
        #[cfg(feature = "dev-riscv")]
        crate::dev::riscv::dt::publish(
            ctx.hosts(),
            &self.region,
            Arc::downgrade(&self.regs) as alloc::sync::Weak<dyn crate::dev::riscv::dt::DtSource>,
        )?;
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.regs.state.lock();
            *state = State::default();
        }
        self.regs.drive(false);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != "irq" {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("a 16550 drives one pin, `irq`"),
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
        // filled from the host and a refused transmission has to be retried,
        // and the scheduler is the only thing allowed to decide when
        // (`CLAUDE.md`: a device never reads the wall clock).
        true
    }

    fn run(&self, budget: Budget) -> Consumed {
        self.regs.pump();
        Consumed::new(budget.ticks)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.regs.state.lock();
        w.write_seq_len(state.rx.len() as u64)?;
        for byte in &state.rx {
            w.write_u8(*byte)?;
        }
        // The holding register: untimed, never more than one byte.
        match state.tx.front().copied() {
            None => w.write_bool(false)?,
            Some(byte) => {
                w.write_bool(true)?;
                w.write_u8(byte)?;
            }
        }
        for byte in [
            state.ier,
            state.lcr,
            state.mcr,
            state.fcr,
            state.scr,
            state.errors,
        ] {
            w.write_u8(byte)?;
        }
        w.write_u16(state.divisor)?;
        w.write_bool(state.thre_latch)
        // The port's queues are the host's state, not the machine's, and are
        // deliberately absent (`ROADMAP.md` §4.5).
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let count = r.read_seq_len(1)? as usize;
        if count > FIFO_DEPTH {
            return Err(Error::State(alloc::format!(
                "snapshot has {count} byte(s) in a {FIFO_DEPTH}-byte receive FIFO"
            )));
        }
        let mut state = State::default();
        for _ in 0..count {
            state.rx.push_back(r.read_u8()?);
        }
        if r.read_bool()? {
            state.tx.push_back(r.read_u8()?);
        }
        state.ier = r.read_u8()?;
        state.lcr = r.read_u8()?;
        state.mcr = r.read_u8()?;
        state.fcr = r.read_u8()?;
        state.scr = r.read_u8()?;
        state.errors = r.read_u8()?;
        state.divisor = r.read_u16()?;
        state.thre_latch = r.read_bool()?;
        *self.regs.state.lock() = state;
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Uart16550 {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Uart16550::new(props)?)))
}

/// What the validator should know about `uart.ns16550`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("port", ValueKind::Str))
        .prop(PropSchema::new("frequency", ValueKind::Uint).range(1, u64::from(u32::MAX)))
        .region("")
        .region("regs")
        .port("irq", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
    use crate::host::chardev::CharPort;

    fn wired() -> (Uart16550, Arc<CharPort>) {
        let port = Arc::new(CharPort::new());
        let uart = Uart16550::with_port(
            Arc::clone(&port) as Arc<dyn CharDevice>,
            "test".to_string(),
            DEFAULT_FREQUENCY_HZ,
        );
        (uart, port)
    }

    fn peek(u: &Uart16550, index: u64) -> u8 {
        let mut byte = [0u8; 1];
        u.regs
            .read(index, &mut byte, MemAttrs::DEFAULT)
            .expect("a byte read is legal");
        byte[0]
    }

    fn poke(u: &Uart16550, index: u64, value: u8) {
        u.regs
            .write(index, &[value], MemAttrs::DEFAULT)
            .expect("a byte write is legal");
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

    fn with_irq() -> (Uart16550, Arc<CharPort>, Arc<Probe>) {
        let (uart, port) = wired();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        uart.connect("irq", WireSource::new(wire, id))
            .expect("a 16550 drives irq");
        (uart, port, probe)
    }

    #[test]
    fn a_byte_written_to_thr_reaches_the_host() {
        let (uart, port) = wired();
        poke(&uart, 0, b'A');
        assert_eq!(port.drain(), b"A".to_vec());
        assert_eq!(peek(&uart, 5) & (LSR_THRE | LSR_TEMT), LSR_THRE | LSR_TEMT);
    }

    #[test]
    fn a_byte_fed_by_the_host_is_read_from_rbr_once() {
        let (uart, port) = wired();
        port.feed(b"hi");
        uart.pump();
        assert_eq!(peek(&uart, 5) & LSR_DR, LSR_DR);
        assert_eq!(peek(&uart, 0), b'h');
        assert_eq!(peek(&uart, 0), b'i');
        assert_eq!(peek(&uart, 5) & LSR_DR, 0);
        assert_eq!(peek(&uart, 0), 0, "an empty FIFO reads as zero");
    }

    #[test]
    fn the_registers_repeat_because_only_three_address_lines_are_decoded() {
        let (uart, _port) = wired();
        poke(&uart, 7, 0x5a);
        assert_eq!(peek(&uart, 7), 0x5a);
        assert_eq!(peek(&uart, 0x0f), 0x5a, "offset 15 is offset 7");
        assert_eq!(peek(&uart, 0xff), 0x5a);
    }

    #[test]
    fn the_scratch_register_is_how_software_finds_the_chip() {
        let (uart, _port) = wired();
        for probe in [0x00u8, 0xa5, 0xff] {
            poke(&uart, 7, probe);
            assert_eq!(peek(&uart, 7), probe);
        }
    }

    #[test]
    fn dlab_swaps_the_first_two_registers_for_the_divisor() {
        let (uart, port) = wired();
        poke(&uart, 3, LCR_DLAB);
        poke(&uart, 0, 0x0c);
        poke(&uart, 1, 0x01);
        assert_eq!(peek(&uart, 0), 0x0c);
        assert_eq!(peek(&uart, 1), 0x01);
        assert!(port.drain().is_empty(), "and nothing was transmitted");

        // Clearing DLAB gives the data and enable registers back.
        poke(&uart, 3, 0x03);
        poke(&uart, 0, b'X');
        assert_eq!(port.drain(), b"X".to_vec());
    }

    #[test]
    fn received_data_raises_the_interrupt_and_reading_it_clears_it() {
        let (uart, port, probe) = with_irq();
        port.feed(b"z");
        uart.pump();
        assert_eq!(probe.level.load(Ordering::Relaxed), 0, "not enabled yet");

        poke(&uart, 1, IER_ERBFI);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
        assert_eq!(peek(&uart, 2) & 0x0f, IIR_RDA);
        assert_eq!(peek(&uart, 0), b'z');
        assert_eq!(probe.level.load(Ordering::Relaxed), 0);
        assert_eq!(peek(&uart, 2) & 0x0f, IIR_NONE);
    }

    #[test]
    fn enabling_the_transmit_interrupt_with_an_empty_holding_register_raises_one() {
        // The case a naive edge model gets wrong, and the reason a driver can
        // start a transmission at all.
        let (uart, _port, probe) = with_irq();
        poke(&uart, 1, IER_ETBEI);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
        assert_eq!(peek(&uart, 2) & 0x0f, IIR_THRE);
        // And reading IIR is the acknowledgement.
        assert_eq!(probe.level.load(Ordering::Relaxed), 0);
        // Writing a byte arms it again, because the byte leaves immediately.
        poke(&uart, 0, b'q');
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn line_status_beats_received_data_beats_transmitter_empty() {
        let (uart, port, _probe) = with_irq();
        poke(&uart, 1, IER_ERBFI | IER_ETBEI | IER_ELSI);
        port.feed(b"x");
        uart.pump();
        assert_eq!(peek(&uart, 2) & 0x0f, IIR_RDA, "data beats THRE");

        // Overrun the FIFO to raise a line status condition. Through
        // loopback, because bytes the host is still holding are not bytes the
        // receiver has lost: the port pushes back rather than overrunning.
        poke(&uart, 4, MCR_LOOP);
        for _ in 0..=FIFO_DEPTH {
            poke(&uart, 0, b'y');
        }
        assert_eq!(peek(&uart, 2) & 0x0f, IIR_RLS, "and line status beats both");
        assert_eq!(peek(&uart, 5) & LSR_OE, LSR_OE);
        assert_eq!(peek(&uart, 5) & LSR_OE, 0, "reading LSR clears it");
    }

    #[test]
    fn a_host_that_will_not_take_a_byte_stalls_the_transmitter() {
        // Back pressure arrives as the hardware would deliver it, rather than
        // as a dropped character.
        let (uart, port) = wired();
        // Fill the port so nothing more fits.
        while port.writable() {
            port.write(b".");
        }
        poke(&uart, 0, b'A');
        assert_eq!(peek(&uart, 5) & LSR_THRE, 0, "the holding register is full");
        let _ = port.drain();
        uart.pump();
        assert_eq!(peek(&uart, 5) & LSR_THRE, LSR_THRE);
        assert_eq!(port.drain(), b"A".to_vec(), "and the byte was not lost");
    }

    #[test]
    fn loopback_ties_the_transmitter_to_the_receiver() {
        let (uart, port) = wired();
        poke(&uart, 4, MCR_LOOP);
        poke(&uart, 0, b'L');
        assert!(port.drain().is_empty(), "nothing reaches the host");
        assert_eq!(peek(&uart, 5) & LSR_DR, LSR_DR);
        assert_eq!(peek(&uart, 0), b'L');
    }

    #[test]
    fn loopback_crosses_the_modem_outputs_onto_the_inputs_the_data_sheet_names() {
        // PC16550D §8.6.8: in loopback MSR bit 4 (CTS) "is equivalent to RTS
        // in the MCR" (bit 1), bit 5 (DSR) to DTR (bit 0), bit 6 (RI) to
        // OUT 1 (bit 2) and bit 7 (DCD) to OUT 2 (bit 3).
        let (uart, _port) = wired();
        for (mcr, msr, what) in [
            (0x01, 0x20, "DTR appears as DSR"),
            (0x02, 0x10, "RTS appears as CTS"),
            (0x04, 0x40, "OUT1 appears as RI"),
            (0x08, 0x80, "OUT2 appears as DCD"),
            // What a driver's presence test writes — OUT2 and RTS — and the
            // DCD and CTS it expects back.
            (0x0a, 0x90, "OUT2|RTS appears as DCD|CTS"),
        ] {
            poke(&uart, 4, MCR_LOOP | mcr);
            assert_eq!(peek(&uart, 6) & 0xf0, msr, "{what}");
        }
        poke(&uart, 4, 0x0f);
        assert_eq!(peek(&uart, 6), 0, "out of loopback nothing is attached");
    }

    #[test]
    fn the_fifo_control_register_reports_a_16550a() {
        let (uart, _port) = wired();
        assert_eq!(peek(&uart, 2) & IIR_FIFO_ENABLED, 0, "FIFOs start off");
        poke(&uart, 2, 0x01);
        assert_eq!(peek(&uart, 2) & IIR_FIFO_ENABLED, IIR_FIFO_ENABLED);
    }

    #[test]
    fn clearing_the_receive_fifo_discards_what_was_in_it() {
        let (uart, port) = wired();
        port.feed(b"abc");
        uart.pump();
        poke(&uart, 2, 0x01 | 0x02);
        assert_eq!(peek(&uart, 5) & LSR_DR, 0);
    }

    #[test]
    fn a_debug_read_pops_nothing_and_a_debug_write_is_refused() {
        let (uart, port) = wired();
        port.feed(b"k");
        uart.pump();
        let mut byte = [0u8; 1];
        uart.regs.read(0, &mut byte, MemAttrs::DEBUG).unwrap();
        assert_eq!(byte[0], b'k');
        assert_eq!(peek(&uart, 5) & LSR_DR, LSR_DR, "still there");
        assert_eq!(peek(&uart, 0), b'k');

        assert!(uart.regs.write(0, b"x", MemAttrs::DEBUG).is_err());
        assert!(port.drain().is_empty());
    }

    #[test]
    fn an_access_that_is_not_a_single_byte_is_refused() {
        let (uart, _port) = wired();
        assert!(uart.regs.read(0, &mut [0u8; 2], MemAttrs::DEFAULT).is_err());
        assert!(uart.regs.write(0, &[0u8; 4], MemAttrs::DEFAULT).is_err());
    }

    #[test]
    fn a_snapshot_round_trips_the_register_file_and_the_fifo() {
        let (saved, port) = wired();
        port.feed(b"abc");
        saved.pump();
        poke(&saved, 3, LCR_DLAB);
        poke(&saved, 0, 0x0c);
        poke(&saved, 3, 0x1b);
        poke(&saved, 1, IER_ERBFI);
        poke(&saved, 7, 0x77);

        let mut shape = MachineShape::new();
        shape.add_device("uart", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("uart", CLASS.name, CLASS.version).unwrap();
            saved.save(&mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();

        let (restored, _other) = wired();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("uart", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        restored.load(&mut chunk.reader()).unwrap();

        assert_eq!(peek(&restored, 3), 0x1b);
        assert_eq!(peek(&restored, 7), 0x77);
        assert_eq!(peek(&restored, 1), IER_ERBFI);
        assert_eq!(peek(&restored, 0), b'a', "and the FIFO came back");
        assert!(restored.irq_asserted());
    }

    #[test]
    fn properties_are_checked_rather_than_ignored() {
        let uart = Uart16550::new(&Props::new().with("frequency", 1_843_200u64))
            .expect("a frequency is legal");
        assert_eq!(uart.frequency_hz(), 1_843_200);
        assert_eq!(uart.port_name(), DEFAULT_PORT);
        assert!(Uart16550::new(&Props::new().with("prot", "x")).is_err());
    }
}
