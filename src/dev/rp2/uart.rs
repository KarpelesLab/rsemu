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
//! # What that model does and does not do for pico-sdk
//!
//! * **No baud timing.** `UARTIBRD`/`UARTFBRD` are stored and read back, and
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
//! * No modem lines, no break, parity or framing errors.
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
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::space::{MemAttrs, MemOps, MemResult, Region, RegionKind, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::arm::pl011::Pl011;
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::host::chardev::CharDevice;
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "rp.uart";

/// The snapshot is the PL011's, so this moves with that encoding.
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

/// The name of the interrupt output.
pub const IRQ_PIN: &str = "irq";

/// The transmit DMA request output (`DREQ_UARTn_TX`).
pub const TX_DREQ_PIN: &str = "tx-dreq";
/// The receive DMA request output (`DREQ_UARTn_RX`).
pub const RX_DREQ_PIN: &str = "rx-dreq";

/// `UARTFR` and its two FIFO flags.
const UARTFR: u64 = 0x018;
const FR_RXFE: u32 = 1 << 4;
const FR_TXFF: u32 = 1 << 5;
/// `UARTDMACR` and its two enables.
const UARTDMACR: u64 = 0x048;
const DMACR_RXDMAE: u32 = 1 << 0;
const DMACR_TXDMAE: u32 = 1 << 1;

/// `UARTPERIPHID2`.
const UARTPERIPHID2: u64 = 0xfe8;
/// What it reads on an RP2350: revision 3 (r1p5), designer nibble 4.
const PERIPHID2_R1P5: u32 = 0x34;

/// The interposer: whole-register accesses forwarded to the PL011's own
/// register file, with an alias write turned into a read-modify-write.
struct Interposer {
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

impl RegBlock for Interposer {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        if offset == UARTPERIPHID2 {
            return Ok(PERIPHID2_R1P5);
        }
        let value = self.read_word(offset, attrs)?;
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
        self.pl011.write(offset, &value.to_le_bytes(), attrs)?;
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
        self.refresh_dreq();
    }
}

/// An RP2350 UART: a [`Pl011`] behind the atomic-alias bus interposer.
#[derive(Debug)]
pub struct Uart {
    pl011: Arc<Pl011>,
    interposer: Arc<Interposer>,
    region: RegionRef,
}

impl Uart {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind, or is one
    /// this class does not know — the PL011's own validation.
    pub fn new(props: &Props) -> Result<Uart> {
        Uart::wrap(Pl011::new(props)?)
    }

    /// Build one against a character device the caller already has.
    ///
    /// # Errors
    ///
    /// As [`Uart::wrap`].
    pub fn with_port(port: Arc<dyn CharDevice>, port_name: String) -> Result<Uart> {
        // The clock rate is only ever reported to a device tree.
        Uart::wrap(Pl011::with_port(port, port_name, 1))
    }

    /// Put the interposer in front of `pl011`.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if the PL011 does not expose its register block as
    /// an I/O region, which would be a change in that model.
    pub fn wrap(pl011: Pl011) -> Result<Uart> {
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
        self.interposer.refresh_dreq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.interposer.reset.save(w)?;
        self.pl011.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.interposer.reset.load(r)?;
        self.pl011.load(r)?;
        self.interposer.refresh_dreq();
        Ok(())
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
        let consumed = self.pl011.run(budget);
        // The host may have delivered a byte, or taken one that was held.
        self.interposer.refresh_dreq();
        consumed
    }
}

impl Instance for Uart {}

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
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out)
            .port(TX_DREQ_PIN, PortDir::Out)
            .port(RX_DREQ_PIN, PortDir::Out)
            .port(resetin::RESET_PIN, PortDir::In),
    ]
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
