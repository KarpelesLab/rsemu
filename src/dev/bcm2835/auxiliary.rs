//! The BCM2835 auxiliary peripherals: the mini UART (UART1) and the two
//! universal SPI masters (SPI1 and SPI2), which share one register page, one
//! enable register and one interrupt.
//!
//! # Register map
//!
//! Offsets from the block, which Broadcom places at bus address `0x7E215000`
//! (ARM physical `0x20215000`). The register table on p. 8 of the document has
//! several SPI addresses wrong; the per-register pages (pp. 26–27) are right,
//! and the errata list says so. These are the corrected offsets:
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x00` | `AUXIRQ` | bit 0 mini UART, 1 SPI1, 2 SPI2: the sub-block's interrupt is pending |
//! | `0x04` | `AUXENB` | the three enables; a disabled sub-block's registers read zero and ignore writes |
//! | `0x40` | `AUX_MU_IO` | the FIFOs, or the baud register's low byte while `DLAB` is set |
//! | `0x44` | `AUX_MU_IER` | interrupt enables, or the baud register's high byte while `DLAB` is set |
//! | `0x48` | `AUX_MU_IIR` | interrupt identification; a write clears the FIFOs |
//! | `0x4c` | `AUX_MU_LCR` | data size, break, `DLAB` |
//! | `0x50` | `AUX_MU_MCR` | `RTS` |
//! | `0x54` | `AUX_MU_LSR` | data ready, transmitter can accept, transmitter idle |
//! | `0x58` | `AUX_MU_MSR` | `CTS` |
//! | `0x5c` | `AUX_MU_SCRATCH` | a byte of storage |
//! | `0x60` | `AUX_MU_CNTL` | receiver and transmitter enables, auto flow control (stored) |
//! | `0x64` | `AUX_MU_STAT` | the extended status, with both FIFO levels |
//! | `0x68` | `AUX_MU_BAUD` | the sixteen-bit baud register |
//! | `0x80`/`0xc0` | `AUXSPIx_CNTL0` | speed, chip-select pattern, variable width/CS, enable, edges, bit order, shift length |
//! | `0x84`/`0xc4` | `AUXSPIx_CNTL1` | CS-high time, the two interrupt enables, shift-in order, keep input |
//! | `0x88`/`0xc8` | `AUXSPIx_STAT` | FIFO levels and flags, busy, bit count |
//! | `0x8c`/`0xcc` | `AUXSPIx_PEEK` | the oldest received entry, not taken |
//! | `0xa0`–`0xac`/`0xe0`–`0xec` | `AUXSPIx_IO` | transmit, then de-assert CS; reading takes a received entry |
//! | `0xb0`–`0xbc`/`0xf0`–`0xfc` | `AUXSPIx_TXHOLD` | transmit, and keep CS asserted |
//!
//! Every register is read at any width up to 32 bits; a narrower read sees
//! its byte lanes and only a read of lane 0 has a side effect. Writes land on
//! lane 0 of a register (offset a multiple of four), at any width.
//!
//! # The mini UART
//!
//! Eight-deep FIFOs each way on the character-device seam
//! ([`host::chardev`](crate::host::chardev)), the way `uart.pl011` is: a
//! byte written to `AUX_MU_IO` is offered to the host port at once and stays
//! in the transmit FIFO if the port will not take it, so a guest that floods
//! the console waits on `LSR` bit 5 exactly as on the part. The receive FIFO
//! is filled from the port only while it has room, so a character is never
//! dropped and the receiver-overrun bits never set: the host side pushes back
//! rather than losing input.
//!
//! The corrections the errata make to chapter 2.2, which this follows:
//!
//! * the register titles on pp. 12 and 13 are swapped: `0x44` is `IER` and
//!   `0x48` is `IIR`;
//! * `IER` bit 0 enables the **receive** interrupt and bit 1 the
//!   **transmit** interrupt — the reverse of the table. The errata also
//!   report that bits 3:2 must be set on the part for interrupts to arrive;
//!   they are stored here and not required, which is lenient in a direction
//!   no correct driver can notice;
//! * `LCR` selects eight-bit mode with the value 3 (bits 1:0 both set), as a
//!   16550 does — with anything else the UART is in seven-bit mode and the
//!   top bit of every character is lost each way;
//! * `MSR`'s CTS status is bit 4, not bit 5. CTS is not wired here, and reads
//!   as asserted, which is what lets a flow-controlled transmitter run.
//!
//! The interrupt identification reads `0xc0` (both FIFO-enable bits, always
//! set) with bits 2:1 = `10` for a waiting received byte, `01` for an empty
//! transmitter, received data taking priority, and bit 0 *clear* while either
//! is pending. The baud register is stored and has no effect on the rate:
//! a character takes no virtual time to cross the port.
//!
//! # The SPI masters
//!
//! Four-entry, 32-bit transmit and receive FIFOs. Each transmit entry is one
//! *beat*: its length is `CNTL0`'s shift length, or in variable-width mode
//! bits 28:24 of the entry, whose data then sits in bits 23:0; its chip
//! select is `CNTL0`'s pattern or, in variable-CS mode, bits 31:29 of the
//! entry. The pattern is the level of the three active-low `CS_n` pins, so a
//! clear bit `n` selects chip select `n` on the master's [`SpiBus`]; a
//! pattern of all ones selects nothing. An entry written through an `IO`
//! address releases the chip select at the end of its beat, one written
//! through `TXHOLD` keeps it asserted for the next (§2.3.3, "long bit
//! streams").
//!
//! A beat is exchanged with the selected slave in one call, MSB first on the
//! wire: with `CNTL0` bit 6 (shift out MS bit first) the beat's own top bit
//! leads — bit `length − 1` in fixed mode and bit 23 in variable-width mode,
//! as §2.3.4 says ("the first bit shifted out will be bit 23"), so a short
//! variable-width beat is left-aligned in the 24-bit field — and without it
//! the beat is bit-reversed so that bit 0 leads. What comes back is taken in
//! the same way under `CNTL1` bit 1, and with `CNTL1` bit 0 (keep input) is
//! shifted onto what the receive shift register already held rather than
//! replacing it: 0x81 then 0x46 gives 0x0081 and then 0x8146, the document's
//! example. The fixed-mode alignment is the document's least clear point
//! ("bit 15 or bit 11"); right-aligned is the reading that makes the shift
//! length mean what it says.
//!
//! Beats run the instant the master is enabled and has one waiting, in zero
//! virtual time, so the busy bit and the bit count only ever read zero
//! between accesses, and a master stalls only when its receive FIFO is full
//! of unread entries. `STAT` follows the errata's corrected layout (pp. 25):
//! transmit level 27:24, receive level 19:16, transmit full 10, transmit
//! empty 9, receive full 8, receive empty 7, busy 6, bit count 5:0 — which is
//! why it reads `0x280` out of reset. The speed field, the hold times, the
//! clock edges, post-input mode and the CS-high time are stored and change
//! nothing, for the same reason. With no bus bound (`spi1-bus` and
//! `spi2-bus` are optional) MISO reads all ones.
//!
//! # The interrupt
//!
//! `irq` is the one AUX request (GPU interrupt 29), high while any enabled
//! sub-block's own condition holds: for the UART an enabled receive or
//! transmit condition; for a SPI master `CNTL1` bit 7 with the transmit FIFO
//! empty, or bit 6 with the master idle. `AUXIRQ` shows the three.
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals* (2012), chapter 2 ("Auxiliaries:
//! UART1 & SPI1, SPI2"), §2.1.1 for `AUXIRQ`/`AUXENB`, §2.2 for the mini
//! UART and §2.3 for the SPI masters; and the public *BCM2835 datasheet
//! errata* (eLinux.org), entries p8, p12, p13, p14, p15, p17, p18, p24, p25
//! and p26, as noted above. No driver, firmware or emulator source of any
//! licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{ChipSelect, SpiBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;
use crate::core::wire::{Level, WireSource};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.aux";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x100;

/// The AUX interrupt output.
pub const IRQ_PIN: &str = "irq";

/// The character port the mini UART uses when the machine file names none.
pub const DEFAULT_PORT: &str = "serial1";

/// Characters each mini UART FIFO holds (§2.2).
pub const UART_FIFO_DEPTH: usize = 8;

/// Entries each SPI master FIFO holds (§2.3).
pub const SPI_FIFO_DEPTH: usize = 4;

const AUXIRQ: u64 = 0x00;
const AUXENB: u64 = 0x04;
const MU_IO: u64 = 0x40;
const MU_IER: u64 = 0x44;
const MU_IIR: u64 = 0x48;
const MU_LCR: u64 = 0x4c;
const MU_MCR: u64 = 0x50;
const MU_LSR: u64 = 0x54;
const MU_MSR: u64 = 0x58;
const MU_SCRATCH: u64 = 0x5c;
const MU_CNTL: u64 = 0x60;
const MU_STAT: u64 = 0x64;
const MU_BAUD: u64 = 0x68;

/// The two SPI masters' register blocks.
const SPI_BASE: [u64; 2] = [0x80, 0xc0];

const ENB_UART: u32 = 1 << 0;

const IER_RX: u8 = 1 << 0;
const IER_TX: u8 = 1 << 1;
const LCR_DLAB: u8 = 1 << 7;
const CNTL_RX_EN: u8 = 1 << 0;
const CNTL_TX_EN: u8 = 1 << 1;

const CNTL0_SHIFT_LEN: u32 = 0x3f;
const CNTL0_MS_OUT: u32 = 1 << 6;
const CNTL0_CLEAR: u32 = 1 << 9;
const CNTL0_ENABLE: u32 = 1 << 11;
const CNTL0_VAR_WIDTH: u32 = 1 << 14;
const CNTL0_VAR_CS: u32 = 1 << 15;
const CNTL1_KEEP: u32 = 1 << 0;
const CNTL1_MS_IN: u32 = 1 << 1;
const CNTL1_DONE_IRQ: u32 = 1 << 6;
const CNTL1_TXE_IRQ: u32 = 1 << 7;
/// The `CNTL1` bits that exist: 10:8, 7, 6, 1, 0 (errata, p24).
const CNTL1_MASK: u32 = 0x7c3;

/// The mini UART's state.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Uart {
    tx: VecDeque<u8>,
    rx: VecDeque<u8>,
    ier: u8,
    lcr: u8,
    mcr: u8,
    scratch: u8,
    cntl: u8,
    baud: u16,
}

impl Uart {
    fn reset() -> Uart {
        Uart {
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            ier: 0,
            lcr: 0,
            mcr: 0,
            scratch: 0,
            cntl: CNTL_RX_EN | CNTL_TX_EN,
            baud: 0,
        }
    }

    /// Seven-bit mode loses the top bit of every character (errata, p14).
    fn char_mask(&self) -> u8 {
        if self.lcr & 3 == 3 { 0xff } else { 0x7f }
    }

    fn rx_pending(&self) -> bool {
        self.ier & IER_RX != 0 && !self.rx.is_empty()
    }

    fn tx_pending(&self) -> bool {
        self.ier & IER_TX != 0 && self.tx.is_empty()
    }

    fn irq(&self) -> bool {
        self.rx_pending() || self.tx_pending()
    }

    fn iir(&self) -> u32 {
        let id = if self.rx_pending() {
            0b10
        } else if self.tx_pending() {
            0b01
        } else {
            0
        };
        0xc0 | (id << 1) | u32::from(id == 0)
    }

    fn lsr(&self) -> u32 {
        let mut v = 0;
        if !self.rx.is_empty() {
            v |= 1 << 0;
        }
        if self.tx.len() < UART_FIFO_DEPTH {
            v |= 1 << 5;
        }
        if self.tx.is_empty() {
            v |= 1 << 6;
        }
        v
    }

    fn stat(&self) -> u32 {
        let mut v = 0u32;
        if !self.rx.is_empty() {
            v |= 1 << 0;
        }
        if self.tx.len() < UART_FIFO_DEPTH {
            v |= 1 << 1;
        } else {
            v |= 1 << 5;
        }
        // The receiver is idle between characters, which is always.
        v |= 1 << 2;
        if self.tx.is_empty() {
            v |= (1 << 3) | (1 << 8) | (1 << 9);
        }
        // RTS (bit 6) follows MCR when auto flow is off; CTS (bit 7) reads
        // asserted, as in MSR.
        if self.mcr & 2 != 0 {
            v |= 1 << 6;
        }
        v |= 1 << 7;
        v | ((self.rx.len() as u32) << 16) | ((self.tx.len() as u32) << 24)
    }
}

/// One transmit FIFO entry: the word and whether it keeps CS asserted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Beat {
    word: u32,
    hold: bool,
}

/// One SPI master's state.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Spi {
    cntl0: u32,
    cntl1: u32,
    tx: VecDeque<Beat>,
    rx: VecDeque<u32>,
    /// What an empty receive FIFO reads: the last data received.
    last_rx: u32,
    /// The receive shift register, which keep-input mode concatenates onto.
    shift: u32,
    /// The chip select held asserted, if any.
    selected: Option<u8>,
}

impl Spi {
    fn reset() -> Spi {
        Spi {
            // Chip-select pattern 111: nothing selected.
            cntl0: 0b111 << 17,
            cntl1: 0,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            last_rx: 0,
            shift: 0,
            selected: None,
        }
    }

    fn busy(&self) -> bool {
        !self.tx.is_empty()
    }

    fn irq(&self) -> bool {
        (self.cntl1 & CNTL1_TXE_IRQ != 0 && self.tx.is_empty())
            || (self.cntl1 & CNTL1_DONE_IRQ != 0 && !self.busy())
    }

    fn stat(&self) -> u32 {
        let mut v = ((self.tx.len() as u32) << 24) | ((self.rx.len() as u32) << 16);
        if self.tx.len() >= SPI_FIFO_DEPTH {
            v |= 1 << 10;
        }
        if self.tx.is_empty() {
            v |= 1 << 9;
        }
        if self.rx.len() >= SPI_FIFO_DEPTH {
            v |= 1 << 8;
        }
        if self.rx.is_empty() {
            v |= 1 << 7;
        }
        if self.busy() {
            v |= 1 << 6;
        }
        v
    }

    /// Whether a beat may run now.
    fn ready(&self) -> bool {
        self.cntl0 & CNTL0_ENABLE != 0
            && self.cntl0 & CNTL0_CLEAR == 0
            && !self.tx.is_empty()
            && self.rx.len() < SPI_FIFO_DEPTH
    }
}

/// `v`'s low `width` bits, reversed.
fn reverse(v: u32, width: u32) -> u32 {
    if width == 0 {
        0
    } else {
        v.reverse_bits() >> (32 - width)
    }
}

/// The mask of the low `width` bits.
fn mask(width: u32) -> u32 {
    if width >= 32 {
        u32::MAX
    } else {
        (1u32 << width) - 1
    }
}

/// How one beat goes onto the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Plan {
    /// The chip select it asserts, if its pattern selects one.
    cs: Option<u8>,
    /// Its length in bits, 0 to 32.
    width: u32,
    /// The word in wire order: the first bit out is bit `width − 1`.
    wire: u32,
}

impl Spi {
    fn plan(&self, beat: Beat) -> Plan {
        let var_width = self.cntl0 & CNTL0_VAR_WIDTH != 0;
        let (width, data, aligned_bits) = if var_width {
            ((beat.word >> 24) & 0x1f, beat.word & 0x00ff_ffff, 24)
        } else {
            ((self.cntl0 & CNTL0_SHIFT_LEN).min(32), beat.word, 0)
        };
        let pattern = if var_width && self.cntl0 & CNTL0_VAR_CS != 0 {
            beat.word >> 29
        } else {
            (self.cntl0 >> 17) & 7
        };
        let cs = (0..3u8).find(|n| pattern & (1 << n) == 0);
        let wire = if self.cntl0 & CNTL0_MS_OUT != 0 {
            if aligned_bits > 0 && width > 0 {
                (data >> (aligned_bits - width.min(aligned_bits))) & mask(width)
            } else {
                data & mask(width)
            }
        } else {
            reverse(data & mask(width), width)
        };
        Plan { cs, width, wire }
    }

    /// Take what came back for a beat of `width` bits.
    fn receive(&mut self, back: u32, width: u32) {
        let back = back & mask(width);
        let new = if self.cntl1 & CNTL1_MS_IN != 0 {
            back
        } else {
            reverse(back, width)
        };
        self.shift = if self.cntl1 & CNTL1_KEEP != 0 {
            if width >= 32 {
                new
            } else {
                (self.shift << width) | new
            }
        } else {
            new
        };
        self.rx.push_back(self.shift);
    }
}

/// Everything guest-visible.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    enables: u32,
    uart: Uart,
    spi: [Spi; 2],
}

impl State {
    fn reset() -> State {
        State {
            enables: 0,
            uart: Uart::reset(),
            spi: [Spi::reset(), Spi::reset()],
        }
    }

    fn enabled(&self, bit: u32) -> bool {
        self.enables & bit != 0
    }

    fn auxirq(&self) -> u32 {
        let mut v = 0;
        if self.enabled(1) && self.uart.irq() {
            v |= 1;
        }
        for n in 0..2 {
            if self.enabled(2 << n) && self.spi[n].irq() {
                v |= 2 << n;
            }
        }
        v
    }
}

struct Registers {
    state: Mutex<State>,
    port: Arc<dyn CharDevice>,
    port_name: String,
    buses: [Option<Arc<SpiBus>>; 2],
    irq: Mutex<Option<WireSource>>,
    /// The chip select each master last put on its bus.
    driven_select: Mutex<[Option<u8>; 2]>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Registers")
            .field("port", &self.port_name)
            .finish_non_exhaustive()
    }
}

impl Registers {
    /// Drive the interrupt from the state. Called with no lock held.
    fn refresh(&self) {
        let level = self.state.lock().auxirq() != 0;
        let out = self.irq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(level));
        }
    }

    /// Put master `n`'s chip select on its bus, if it changed. No lock held.
    fn select(&self, n: usize, cs: Option<u8>) {
        let changed = {
            let mut last = self.driven_select.lock();
            let changed = last[n] != cs;
            last[n] = cs;
            changed
        };
        if changed && let Some(bus) = &self.buses[n] {
            bus.select(cs.map(ChipSelect));
        }
    }

    /// Move characters between the mini UART and the host port.
    fn pump_uart(&self) {
        let mut s = self.state.lock();
        if !s.enabled(ENB_UART) {
            return;
        }
        let mask = s.uart.char_mask();
        if s.uart.cntl & CNTL_TX_EN != 0 {
            while let Some(byte) = s.uart.tx.front().copied() {
                if !self.port.write_byte(byte & mask) {
                    break;
                }
                s.uart.tx.pop_front();
            }
        }
        if s.uart.cntl & CNTL_RX_EN != 0 {
            while s.uart.rx.len() < UART_FIFO_DEPTH {
                let Some(byte) = self.port.read_byte() else {
                    break;
                };
                s.uart.rx.push_back(byte & mask);
            }
        }
    }

    /// Run every beat master `n` can run now.
    fn pump_spi(&self, n: usize) {
        loop {
            let (plan, hold) = {
                let mut s = self.state.lock();
                if !s.enabled(2 << n) || !s.spi[n].ready() {
                    break;
                }
                let Some(beat) = s.spi[n].tx.pop_front() else {
                    break;
                };
                let plan = s.spi[n].plan(beat);
                s.spi[n].selected = plan.cs;
                (plan, beat.hold)
            };
            // Select before the first clock, outside the lock: the slave
            // may reach back into the machine.
            self.select(n, plan.cs);
            let back = match (&self.buses[n], plan.cs, plan.width) {
                (_, _, 0) => 0,
                (Some(bus), Some(_), _) => bus.transfer(plan.wire),
                _ => u32::MAX,
            };
            {
                let mut s = self.state.lock();
                s.spi[n].receive(back, plan.width);
                if !hold {
                    s.spi[n].selected = None;
                }
            }
            if !hold {
                self.select(n, None);
            }
        }
    }

    fn read_reg(&self, s: &mut State, offset: u64, debug: bool) -> u32 {
        match offset {
            AUXIRQ => s.auxirq(),
            AUXENB => s.enables,
            0x40..=0x7f => {
                if !s.enabled(ENB_UART) {
                    return 0;
                }
                let u = &mut s.uart;
                let dlab = u.lcr & LCR_DLAB != 0;
                match offset {
                    MU_IO if dlab => u32::from(u.baud & 0xff),
                    MU_IO => {
                        let byte = if debug {
                            u.rx.front().copied()
                        } else {
                            u.rx.pop_front()
                        };
                        u32::from(byte.unwrap_or(0))
                    }
                    MU_IER if dlab => u32::from(u.baud >> 8),
                    MU_IER => u32::from(u.ier),
                    MU_IIR => u.iir(),
                    MU_LCR => u32::from(u.lcr),
                    MU_MCR => u32::from(u.mcr),
                    // Reading LSR clears the overrun bit, which never sets
                    // here (module docs), so the read has no side effect.
                    MU_LSR => u.lsr(),
                    MU_MSR => 1 << 4,
                    MU_SCRATCH => u32::from(u.scratch),
                    MU_CNTL => u32::from(u.cntl),
                    MU_STAT => u.stat(),
                    MU_BAUD => u32::from(u.baud),
                    _ => 0,
                }
            }
            0x80..=0xff => {
                let n = usize::from(offset >= 0xc0);
                if !s.enabled(2 << n) {
                    return 0;
                }
                let spi = &mut s.spi[n];
                match offset - SPI_BASE[n] {
                    0x00 => spi.cntl0,
                    0x04 => spi.cntl1,
                    0x08 => spi.stat(),
                    0x0c => spi.rx.front().copied().unwrap_or(spi.last_rx),
                    0x20..=0x3f => {
                        if debug {
                            return spi.rx.front().copied().unwrap_or(spi.last_rx);
                        }
                        if let Some(v) = spi.rx.pop_front() {
                            spi.last_rx = v;
                        }
                        spi.last_rx
                    }
                    _ => 0,
                }
            }
            _ => 0,
        }
    }

    /// Write one register; returns which SPI master, if any, may now run.
    fn write_reg(&self, s: &mut State, offset: u64, v: u32) -> Option<usize> {
        match offset {
            AUXENB => s.enables = v & 7,
            0x40..=0x7f => {
                if !s.enabled(ENB_UART) {
                    return None;
                }
                let u = &mut s.uart;
                let dlab = u.lcr & LCR_DLAB != 0;
                match offset {
                    MU_IO if dlab => u.baud = (u.baud & 0xff00) | (v as u16 & 0xff),
                    MU_IO => {
                        if u.tx.len() < UART_FIFO_DEPTH {
                            u.tx.push_back(v as u8);
                        }
                    }
                    MU_IER if dlab => u.baud = (u.baud & 0x00ff) | ((v as u16 & 0xff) << 8),
                    MU_IER => u.ier = v as u8 & 0x0f,
                    MU_IIR => {
                        if v & 2 != 0 {
                            u.rx.clear();
                        }
                        if v & 4 != 0 {
                            u.tx.clear();
                        }
                    }
                    MU_LCR => u.lcr = v as u8 & 0xc3,
                    MU_MCR => u.mcr = v as u8 & 0x02,
                    MU_SCRATCH => u.scratch = v as u8,
                    MU_CNTL => u.cntl = v as u8,
                    MU_BAUD => u.baud = v as u16,
                    _ => {}
                }
            }
            0x80..=0xff => {
                let n = usize::from(offset >= 0xc0);
                if !s.enabled(2 << n) {
                    return None;
                }
                let spi = &mut s.spi[n];
                match offset - SPI_BASE[n] {
                    0x00 => {
                        spi.cntl0 = v;
                        if v & CNTL0_CLEAR != 0 {
                            spi.tx.clear();
                            spi.rx.clear();
                        }
                    }
                    0x04 => spi.cntl1 = v & CNTL1_MASK,
                    r @ 0x20..=0x3f => {
                        // Data is lost when the transmit FIFO is full, and
                        // while the FIFOs are held in reset.
                        if spi.tx.len() < SPI_FIFO_DEPTH && spi.cntl0 & CNTL0_CLEAR == 0 {
                            spi.tx.push_back(Beat {
                                word: v,
                                hold: r >= 0x30,
                            });
                        }
                    }
                    _ => {}
                }
                return Some(n);
            }
            _ => {}
        }
        None
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.is_empty() || dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let lane = offset & 3;
        // Only a read of lane 0 takes from a FIFO.
        let debug = attrs.debug || lane != 0;
        let (v, spi) = {
            let mut s = self.state.lock();
            let reg = offset & !3;
            let v = self.read_reg(&mut s, reg, debug);
            let spi = (!debug && reg >= 0x80).then(|| usize::from(reg >= 0xc0));
            (v, spi)
        };
        let bytes = (v >> (lane * 8)).to_le_bytes();
        dst.copy_from_slice(&bytes[..dst.len()]);
        if !debug {
            // A character taken leaves room for the next one; an entry
            // taken may unstall a master.
            self.pump_uart();
            if let Some(n) = spi {
                self.pump_spi(n);
            }
            self.refresh();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.is_empty() || src.len() > 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debugger write would move a FIFO; it cannot be made harmless.
            return Err(BusError::BadAccess);
        }
        if offset & 3 != 0 {
            return Ok(());
        }
        let mut v = 0u32;
        for (i, b) in src.iter().enumerate() {
            v |= u32::from(*b) << (i * 8);
        }
        let spi = {
            let mut s = self.state.lock();
            self.write_reg(&mut s, offset, v)
        };
        self.pump_uart();
        match spi {
            Some(n) => {
                // A chip select the new pattern no longer holds is released
                // only by a beat that ends; nothing to do here but run.
                self.pump_spi(n);
            }
            None if offset == AUXENB => {
                self.pump_spi(0);
                self.pump_spi(1);
            }
            None => {}
        }
        self.refresh();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
            .with_widths(Width::U8, Width::U32)
            .with_natural_alignment(true)
    }
}

/// The AUX block: the mini UART and SPI1/SPI2.
#[derive(Debug)]
pub struct Aux {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Aux {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a malformed or unknown property.
    pub fn new(props: &Props) -> Result<Aux> {
        let mut r = props.reader();
        let port_name = r.or("port", String::from(DEFAULT_PORT))?;
        let spi1 = r.optional_str("spi1-bus")?.map(ToString::to_string);
        let spi2 = r.optional_str("spi2-bus")?.map(ToString::to_string);
        r.finish()?;
        let attach = |name: Option<String>| -> Result<Option<Arc<SpiBus>>> {
            match name {
                Some(name) => Ok(Some(buses::attach(props, &name)?)),
                None => Ok(None),
            }
        };
        let port = ports::attach(props, &port_name)?;
        Ok(Aux::with_parts(
            port,
            port_name,
            [attach(spi1)?, attach(spi2)?],
        ))
    }

    /// A block whose mini UART talks to `port` and whose masters drive
    /// `buses`.
    #[must_use]
    pub fn with_parts(
        port: Arc<dyn CharDevice>,
        port_name: String,
        buses: [Option<Arc<SpiBus>>; 2],
    ) -> Aux {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            port,
            port_name,
            buses,
            irq: Mutex::with_rank(LockRank::LEAF, None),
            driven_select: Mutex::with_rank(LockRank::LEAF, [None, None]),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Aux { regs, region }
    }

    /// The name of the mini UART's character port.
    #[must_use]
    pub fn port_name(&self) -> &str {
        &self.regs.port_name
    }

    /// Move characters between the mini UART and the host: what
    /// [`Device::run`] does, for a test with no scheduler.
    pub fn pump(&self) {
        self.regs.pump_uart();
        self.regs.refresh();
    }

    /// Whether the AUX interrupt is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.regs.state.lock().auxirq() != 0
    }
}

/// The `bcm2835.aux` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 AUX: the mini UART on a character port and the SPI1/SPI2 masters",
    properties: &[
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "the mini UART's character port, by name (default `serial1`)",
        },
        PropertySpec {
            name: "spi1-bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the SPI bus SPI1 masters, by name (none: MISO reads all ones)",
        },
        PropertySpec {
            name: "spi2-bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the SPI bus SPI2 masters, by name (none: MISO reads all ones)",
        },
    ],
    construct: |props| Ok(Box::new(Aux::new(props)?)),
};

impl Device for Aux {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::reset();
        self.regs.select(0, None);
        self.regs.select(1, None);
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("the AUX block drives one pin, `irq`"),
            });
        }
        *self.regs.irq.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.refresh();
    }

    fn is_runnable(&self) -> bool {
        // The receiver is filled from the host and a refused character
        // retried, and the scheduler decides when.
        true
    }

    fn run(&self, budget: Budget) -> Consumed {
        self.pump();
        Consumed::new(budget.ticks)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        w.write_u32(s.enables)?;
        let u = &s.uart;
        for fifo in [&u.tx, &u.rx] {
            let bytes: Vec<u8> = fifo.iter().copied().collect();
            w.write_bytes(&bytes)?;
        }
        for v in [u.ier, u.lcr, u.mcr, u.scratch, u.cntl] {
            w.write_u8(v)?;
        }
        w.write_u16(u.baud)?;
        for spi in &s.spi {
            w.write_u32(spi.cntl0)?;
            w.write_u32(spi.cntl1)?;
            w.write_seq_len(spi.tx.len() as u64)?;
            for beat in &spi.tx {
                w.write_u32(beat.word)?;
                w.write_bool(beat.hold)?;
            }
            w.write_seq_len(spi.rx.len() as u64)?;
            for v in &spi.rx {
                w.write_u32(*v)?;
            }
            w.write_u32(spi.last_rx)?;
            w.write_u32(spi.shift)?;
            w.write_u8(spi.selected.unwrap_or(0xff))?;
        }
        Ok(())
        // The port's queues are the host's, not the machine's.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let bad = |what: &str| Error::State(alloc::format!("bcm2835.aux: {what}"));
        let enables = r.read_u32()? & 7;
        let mut uart = Uart::reset();
        let tx = r.read_bytes()?;
        let rx = r.read_bytes()?;
        if tx.len() > UART_FIFO_DEPTH || rx.len() > UART_FIFO_DEPTH {
            return Err(bad("a mini UART FIFO holds 8 characters"));
        }
        uart.tx = tx.iter().copied().collect();
        uart.rx = rx.iter().copied().collect();
        uart.ier = r.read_u8()?;
        uart.lcr = r.read_u8()?;
        uart.mcr = r.read_u8()?;
        uart.scratch = r.read_u8()?;
        uart.cntl = r.read_u8()?;
        uart.baud = r.read_u16()?;
        let mut spi = [Spi::reset(), Spi::reset()];
        for m in &mut spi {
            m.cntl0 = r.read_u32()?;
            m.cntl1 = r.read_u32()?;
            let n = r.read_seq_len(5)? as usize;
            if n > SPI_FIFO_DEPTH {
                return Err(bad("a SPI transmit FIFO holds 4 entries"));
            }
            for _ in 0..n {
                let word = r.read_u32()?;
                let hold = r.read_bool()?;
                m.tx.push_back(Beat { word, hold });
            }
            let n = r.read_seq_len(4)? as usize;
            if n > SPI_FIFO_DEPTH {
                return Err(bad("a SPI receive FIFO holds 4 entries"));
            }
            for _ in 0..n {
                m.rx.push_back(r.read_u32()?);
            }
            m.last_rx = r.read_u32()?;
            m.shift = r.read_u32()?;
            m.selected = match r.read_u8()? {
                0xff => None,
                cs @ 0..=2 => Some(cs),
                _ => return Err(bad("a chip select out of range")),
            };
        }
        let selected = [spi[0].selected, spi[1].selected];
        *self.regs.state.lock() = State { enables, uart, spi };
        // A held chip select is a line this master drives: put it back
        // without an edge (`SpiBus::restore_select`).
        *self.regs.driven_select.lock() = selected;
        for (n, cs) in selected.iter().enumerate() {
            if let (Some(cs), Some(bus)) = (cs, &self.regs.buses[n]) {
                bus.restore_select(Some(ChipSelect(*cs)));
            }
        }
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Aux {}

/// Add this class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this class into the machine graph.
///
/// # Errors
///
/// If the name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Aux::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("port", ValueKind::Str))
        .prop(PropSchema::new("spi1-bus", ValueKind::Str))
        .prop(PropSchema::new("spi2-bus", ValueKind::Str))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::spi::{Format, SpiSlave};
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
    use crate::host::chardev::CharPort;

    /// A slave that answers each word with its complement and records the
    /// traffic: select edges as -1/-2, words as themselves.
    #[derive(Debug, Default)]
    struct Echo {
        log: Mutex<Vec<i64>>,
    }

    impl SpiSlave for Echo {
        fn format(&self) -> Format {
            Format::default()
        }
        fn select(&self, selected: bool) {
            self.log.lock().push(if selected { -1 } else { -2 });
        }
        fn transfer(&self, mosi: u32) -> u32 {
            self.log.lock().push(i64::from(mosi));
            !mosi
        }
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

    fn block() -> (Aux, Arc<CharPort>, Arc<Echo>, Arc<Probe>) {
        let port = Arc::new(CharPort::new());
        let bus = Arc::new(SpiBus::new());
        let echo = Arc::new(Echo::default());
        bus.attach(ChipSelect(1), Arc::clone(&echo) as Arc<dyn SpiSlave>)
            .unwrap();
        let aux = Aux::with_parts(
            Arc::clone(&port) as Arc<dyn CharDevice>,
            "t".to_string(),
            [Some(bus), None],
        );
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        aux.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
        (aux, port, echo, probe)
    }

    fn w(a: &Aux, off: u64, v: u32) {
        a.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(a: &Aux, off: u64) -> u32 {
        let mut b = [0u8; 4];
        a.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn peek(a: &Aux, off: u64) -> u32 {
        let mut b = [0u8; 4];
        a.regs.read(off, &mut b, MemAttrs::DEBUG).unwrap();
        u32::from_le_bytes(b)
    }

    #[test]
    fn a_disabled_block_neither_reads_nor_writes() {
        let (a, port, _, _) = block();
        assert_eq!(r(&a, MU_IIR), 0, "disabled: reads zero");
        w(&a, MU_IO, u32::from(b'x'));
        assert!(port.drain().is_empty(), "and the write went nowhere");
        w(&a, AUXENB, 1);
        assert_eq!(r(&a, AUXENB), 1);
        assert_eq!(r(&a, MU_IIR), 0xc1, "FIFOs on, nothing pending");
        assert_eq!(r(&a, MU_LSR), 0x60, "transmitter empty and idle");
        assert_eq!(r(&a, MU_STAT) & 0x30f, 0x30e);
        assert_eq!(r(&a, MU_CNTL), 3);
        assert_eq!(r(&a, MU_MSR), 0x10, "CTS is bit 4 (errata, p15)");
    }

    #[test]
    fn the_mini_uart_sends_and_receives_through_its_port() {
        let (a, port, _, _) = block();
        w(&a, AUXENB, 1);
        w(&a, MU_LCR, 3);
        for b in b"hi\n" {
            w(&a, MU_IO, u32::from(*b));
        }
        assert_eq!(port.drain(), b"hi\n");
        port.feed(b"ok");
        a.pump();
        assert_eq!(r(&a, MU_LSR) & 1, 1);
        assert_eq!(r(&a, MU_STAT) >> 16 & 0xf, 2, "two in the receive FIFO");
        assert_eq!(
            peek(&a, MU_IO),
            u32::from(b'o'),
            "a debug read pops nothing"
        );
        assert_eq!(r(&a, MU_IO), u32::from(b'o'));
        assert_eq!(r(&a, MU_IO), u32::from(b'k'));
        assert_eq!(r(&a, MU_LSR) & 1, 0);
    }

    #[test]
    fn seven_bit_mode_drops_the_top_bit() {
        let (a, port, _, _) = block();
        w(&a, AUXENB, 1);
        w(&a, MU_LCR, 1);
        w(&a, MU_IO, 0xc1);
        assert_eq!(port.drain(), [0x41]);
    }

    #[test]
    fn dlab_reaches_the_baud_register() {
        let (a, port, _, _) = block();
        w(&a, AUXENB, 1);
        w(&a, MU_LCR, 0x83);
        w(&a, MU_IO, 0x0e);
        w(&a, MU_IER, 0x01);
        assert_eq!(r(&a, MU_BAUD), 0x010e);
        assert!(port.drain().is_empty(), "the IO write was the baud byte");
        w(&a, MU_LCR, 3);
        w(&a, MU_BAUD, 270);
        assert_eq!(r(&a, MU_BAUD), 270);
    }

    #[test]
    fn a_refusing_port_backs_up_the_transmit_fifo() {
        let (a, port, _, _) = block();
        w(&a, AUXENB, 1);
        w(&a, MU_LCR, 3);
        w(&a, MU_CNTL, CNTL_RX_EN.into()); // transmitter off: nothing leaves
        for i in 0..10 {
            w(&a, MU_IO, i);
        }
        assert_eq!(r(&a, MU_STAT) >> 24 & 0xf, 8, "eight held, two lost");
        assert_eq!(r(&a, MU_LSR) & 0x20, 0, "cannot accept");
        w(&a, MU_CNTL, 3);
        assert_eq!(port.drain(), [0, 1, 2, 3, 4, 5, 6, 7]);
    }

    #[test]
    fn the_uart_interrupts_follow_the_corrected_enables() {
        let (a, port, _, probe) = block();
        w(&a, AUXENB, 1);
        assert_eq!(probe.level.load(Ordering::Relaxed), 0);
        w(&a, MU_IER, u32::from(IER_TX)); // bit 1: transmit (errata, p12)
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
        assert_eq!(r(&a, MU_IIR), 0xc2, "transmit holding register empty");
        assert_eq!(r(&a, AUXIRQ), 1);
        w(&a, MU_IER, u32::from(IER_RX));
        assert_eq!(probe.level.load(Ordering::Relaxed), 0);
        port.feed(b"z");
        a.pump();
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
        assert_eq!(r(&a, MU_IIR), 0xc4, "receiver holds a byte");
        w(&a, MU_IIR, 2);
        assert_eq!(
            probe.level.load(Ordering::Relaxed),
            0,
            "receive FIFO cleared"
        );
    }

    #[test]
    fn a_spi_master_runs_beats_and_releases_cs_after_io() {
        let (a, _, echo, probe) = block();
        w(&a, AUXENB, 2);
        assert_eq!(r(&a, 0x88), 0x280, "the errata's reset value");
        // Enable, MS bit first, 8 bits, CS pattern 101 (CS1 low).
        w(&a, 0x80, CNTL0_ENABLE | CNTL0_MS_OUT | (0b101 << 17) | 8);
        w(&a, 0x84, CNTL1_MS_IN);
        w(&a, 0xb0, 0x9f); // TXHOLD: keep CS
        w(&a, 0xa0, 0x00); // IO: release after
        assert_eq!(*echo.log.lock(), [-1, 0x9f, 0x00, -2]);
        assert_eq!(r(&a, 0x88) >> 16 & 0xf, 2);
        assert_eq!(r(&a, 0x8c), 0x60, "peek does not take");
        assert_eq!(r(&a, 0xa0), 0x60);
        assert_eq!(r(&a, 0xa4), 0xff);
        assert_eq!(r(&a, 0xa0), 0xff, "empty: the last data again");
        w(&a, 0x84, CNTL1_MS_IN | CNTL1_DONE_IRQ);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1, "idle");
        assert_eq!(r(&a, AUXIRQ), 2);
    }

    #[test]
    fn variable_width_and_cs_come_from_the_entry() {
        let (a, _, echo, _) = block();
        w(&a, AUXENB, 2);
        w(
            &a,
            0x80,
            CNTL0_ENABLE | CNTL0_MS_OUT | CNTL0_VAR_WIDTH | CNTL0_VAR_CS,
        );
        // CS pattern 101 in 31:29, 12 bits in 28:24, data left-aligned at 23.
        w(&a, 0xa0, (0b101 << 29) | (12 << 24) | 0xabc000);
        assert_eq!(*echo.log.lock(), [-1, 0xabc, -2]);
    }

    #[test]
    fn lsb_first_reverses_the_beat_and_keep_input_concatenates() {
        let (a, _, echo, _) = block();
        w(&a, AUXENB, 2);
        w(&a, 0x80, CNTL0_ENABLE | (0b101 << 17) | 4);
        w(&a, 0x84, CNTL1_MS_IN | CNTL1_KEEP);
        w(&a, 0xa0, 0b0001);
        w(&a, 0xa0, 0b0011);
        assert_eq!(echo.log.lock()[1], 0b1000, "bit 0 first");
        // Echo returns the complement: 0111 then 0011.
        assert_eq!(r(&a, 0xa0), 0b0111);
        assert_eq!(r(&a, 0xa0), 0b0111_0011);
    }

    #[test]
    fn the_unbound_master_reads_all_ones() {
        let (a, _, _, _) = block();
        w(&a, AUXENB, 4);
        w(&a, 0xc0, CNTL0_ENABLE | CNTL0_MS_OUT | (0b110 << 17) | 8);
        w(&a, 0xc4, CNTL1_MS_IN);
        w(&a, 0xe0, 0x12);
        assert_eq!(r(&a, 0xe0), 0xff);
    }

    #[test]
    fn a_full_receive_fifo_stalls_the_master() {
        let (a, _, echo, _) = block();
        w(&a, AUXENB, 2);
        w(&a, 0x80, CNTL0_ENABLE | CNTL0_MS_OUT | (0b101 << 17) | 8);
        for i in 0..8 {
            w(&a, 0xa0, i);
        }
        assert_eq!(r(&a, 0x88) >> 24 & 0xf, 4, "four waiting");
        assert_eq!(r(&a, 0x88) & (1 << 6), 1 << 6, "busy");
        let words = |e: &Echo| e.log.lock().iter().filter(|v| **v >= 0).count();
        assert_eq!(words(&echo), 4);
        r(&a, 0xa0);
        assert_eq!(words(&echo), 5, "one read lets one more run");
    }

    fn snapshot(a: &Aux) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("aux", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut c = wr.chunk("aux", CLASS_NAME, STATE_VERSION).unwrap();
            a.save(&mut c).unwrap();
        }
        wr.to_vec().unwrap()
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, port, _, _) = block();
        w(&a, AUXENB, 7);
        w(&a, MU_LCR, 3);
        w(&a, MU_SCRATCH, 0x5a);
        w(&a, MU_IER, 3);
        port.feed(b"ab");
        a.pump();
        w(&a, 0x80, CNTL0_ENABLE | CNTL0_MS_OUT | (0b101 << 17) | 8);
        w(&a, 0xb0, 0x42); // CS held across the snapshot
        w(&a, 0xc4, CNTL1_TXE_IRQ);
        let bytes = snapshot(&a);
        let (b, _, echo, probe) = block();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("aux", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        b.load(&mut chunk.reader()).unwrap();
        let want = a.regs.state.lock().clone();
        assert_eq!(*b.regs.state.lock(), want);
        assert_eq!(snapshot(&b), bytes);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
        assert!(
            echo.log.lock().is_empty(),
            "restoring the select is no edge"
        );
        w(&b, 0xa0, 0x01);
        assert_eq!(
            *echo.log.lock(),
            [0x01, -2],
            "still selected, then released"
        );
    }
}
