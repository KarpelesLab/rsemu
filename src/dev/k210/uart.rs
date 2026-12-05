//! The K210's UART1–3 (`0x5021_0000`, `0x5022_0000`, `0x5023_0000`; PLIC
//! sources 11–13): Synopsys `DW_apb_uart`.
//!
//! # Why this wraps `uart.ns16550`
//!
//! A `DW_apb_uart` *is* a 16550: the same eight registers, the same `DLAB`
//! latch, the same `IIR` priorities and FIFO control — spread out to a
//! 32-bit stride, with a block of DesignWare registers after them. The tree
//! already has a 16550 ([`Uart16550`], `dev-uart-ns16550`), and the rule is
//! one 16550 core, not two. So this class is that chip **by composition**,
//! as `rp.uart` is the PL011: it puts the register file in its *timed* mode
//! with the DesignWare extensions (`ns16550`'s module docs, "The timed
//! transmitter") and is everything around it — the address decode, the
//! DesignWare registers, the bit clock, the host's end of the line and the
//! DMA requests. Extending the 16550 in place with a stride and a DW
//! register block was the alternative; it would have put a SoC's register
//! map and a lazily-advanced clock inside the one model three PC and
//! RISC-V boards share untimed, where this keeps them out of it.
//!
//! # Registers (SDK `uart.h`, `uart_t`)
//!
//! ```text
//!   0x00 RBR/THR/DLL  0x04 IER/DLH  0x08 IIR/FCR  0x0c LCR  0x10 MCR
//!   0x14 LSR  0x18 MSR  0x1c SCR      the 16550's, register n at 4n
//!   0x20 LPDLL  0x24 LPDLH            storage
//!   0x30–0x6c SRBR/STHR               RBR and THR whatever DLAB says
//!   0x70 FAR  0x74 TFR  0x78 RFW      FIFO access (test) mode: FAR stored
//!   0x7c USR   BUSY, TFNF, TFE, RFNE, RFF
//!   0x80 TFL  0x84 RFL                FIFO levels
//!   0x88 SRR   UR, RFR, XFR           software reset (write-only)
//!   0x8c SRTS 0x90 SBCR 0x94 SDMAM 0x98 SFE 0x9c SRT 0xa0 STET
//!                                      shadows of MCR.RTS, LCR.BC, FCR.DMAM,
//!                                      FCR.FIFOE, FCR.RT, FCR.TET
//!   0xa4 HTX   halt the transmitter   0xa8 DMASA (write-only)
//!   0xac TCR 0xb0 DE_EN 0xb4 RE_EN 0xb8 DET 0xbc TAT   RS485: storage
//!   0xc0 DLF   fractional divisor, 4 bits
//!   0xc4 RAR 0xc8 TAR 0xcc LCR_EXT    9-bit mode: storage
//!   0xf4 CPR  0xf8 UCV  0xfc CTR      component parameters, version, type
//! ```
//!
//! `IER` bit 7, `PTIME`, is the programmable THRE mode the SDK's
//! `uart_configure` turns on: with the FIFOs enabled `LSR.THRE` then means
//! *transmit FIFO full* — which is what the SDK's `uart_channel_putc` polls
//! — and the transmitter-empty interrupt follows `FCR.TET`.
//!
//! # Time
//!
//! **One tick of this device's clock domain is one cycle of the APB clock
//! the UART divides** (`clk_apb0`: the SDK computes the divisor from
//! `sysctl_clock_get_freq(SYSCTL_CLOCK_APB0)`). A bit is `16 × (DLH:DLL) +
//! DLF` ticks — the 16× oversampled divisor with a four-bit fraction, which
//! is how the SDK splits `freq / baud` into `DLH`, `DLL` and `DLF` — and a
//! frame is a start bit, five to eight data bits, the parity bit if
//! `LCR.PEN`, and one, one and a half (five-bit characters) or two stop
//! bits. A character leaves the FIFO for the shift register as its frame
//! starts and is handed to the character port at its last stop bit, the
//! block's next event; `USR.BUSY` and `LSR.TEMT` cover the shift register.
//! `HTX` stops the FIFO feeding it. With no divisor programmed there is no
//! bit clock and a character goes at once `[?]` (the databook says a zero
//! divisor disables the baud clock; nothing would ever be sent, which no
//! firmware wants).
//!
//! **Receiving.** A character the host sent enters the receive FIFO one
//! frame time after the last, while the FIFO has room; the port pushes back
//! rather than overrunning. Received-data-available waits for the `FCR.RT`
//! trigger level, and fewer characters are reported by the character
//! timeout, four character times after the last one in or out. In loopback
//! (`MCR.LOOP`) each character the transmitter finishes is received
//! instead, and the host's line is not listened to.
//!
//! The block is lazily advanced: a register access first catches it up, and
//! frame ends, the next host character and the timeout are its events.
//!
//! # Interrupt and DMA requests
//!
//! `irq` is the 16550's interrupt output. `tx-req` and `rx-req` are levels:
//! with `FCR.DMAM` clear (DMA mode 0) `tx-req` while the transmit FIFO is
//! empty and `rx-req` while the receive FIFO holds anything; with it set and
//! the FIFOs enabled (mode 1), `tx-req` while the transmit FIFO is at or
//! below the `TET` threshold and `rx-req` at the `RT` trigger level or on a
//! timeout (DW_apb_uart databook, "DMA Support").
//!
//! # Not modelled
//!
//! * The busy-detect interrupt (`IIR` = 7, an `LCR` write while busy): `LCR`
//!   is always written.
//! * IrDA (`MCR.SIRE`), auto flow control (`MCR.AFCE`), RS485 (`TCR`,
//!   `DE_EN`, `RE_EN`, `DET`, `TAT`), 9-bit addressing (`RAR`, `TAR`,
//!   `LCR_EXT`) and the low-power divisor: stored, read back, not acted on.
//! * FIFO access mode beyond `FAR` itself: `TFR` reads zero and `RFW`
//!   writes are dropped.
//! * Line errors from the host, and modem status inputs.
//! * `CPR` and `UCV` read values chosen for a 16-deep FIFO with THRE mode,
//!   shadows, FIFO status and DMA extras `[?]` — no public source gives the
//!   K210's configuration; `CTR` is the DesignWare component type
//!   `0x44570110`. The FIFO depth itself (16) is inferred from the SDK's
//!   trigger names (`UART_RECEIVE_FIFO_14`, `UART_SEND_FIFO_8`) `[?]`.
//!
//! # Sources
//!
//! The Kendryte K210 datasheet (memory map, interrupts 11–13); the Kendryte
//! standalone SDK (Copyright 2018 Canaan Inc., Apache-2.0),
//! `lib/drivers/include/uart.h` for the register map and `uart.c` for how
//! firmware programs it (`uart_configure`'s divisor split, `PTIME`, `FCR`)
//! — offsets and fields transcribed as facts, no code reproduced; the
//! Synopsys DW_apb_uart databook for the DesignWare registers and the THRE
//! mode; the PC16550D data sheet through `uart.ns16550`. No emulator source
//! was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireSource};
use crate::dev::uart::ns16550::{FCR_FIFOE, Levels, Uart16550};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "k210.uart";

/// The snapshot chunk version.
const STATE_VERSION: u32 = 1;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";
/// The transmit DMA request.
pub const TX_REQ_PIN: &str = "tx-req";
/// The receive DMA request.
pub const RX_REQ_PIN: &str = "rx-req";

/// How much address space the block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x100;

/// The character port a machine file gets if it names none.
const DEFAULT_PORT: &str = "console";

const LPDLL: u64 = 0x20;
const LPDLH: u64 = 0x24;
const SRBR_FIRST: u64 = 0x30;
const SRBR_LAST: u64 = 0x6c;
const FAR: u64 = 0x70;
const USR: u64 = 0x7c;
const TFL: u64 = 0x80;
const RFL: u64 = 0x84;
const SRR: u64 = 0x88;
const SRTS: u64 = 0x8c;
const SBCR: u64 = 0x90;
const SDMAM: u64 = 0x94;
const SFE: u64 = 0x98;
const SRT: u64 = 0x9c;
const STET: u64 = 0xa0;
const HTX: u64 = 0xa4;
const TCR: u64 = 0xac;
const DE_EN: u64 = 0xb0;
const RE_EN: u64 = 0xb4;
const DET: u64 = 0xb8;
const TAT: u64 = 0xbc;
const DLF: u64 = 0xc0;
const RAR: u64 = 0xc4;
const TAR: u64 = 0xc8;
const LCR_EXT: u64 = 0xcc;
const CPR: u64 = 0xf4;
const UCV: u64 = 0xf8;
const CTR: u64 = 0xfc;

/// `USR` bits.
pub const USR_BUSY: u32 = 1 << 0;
/// Transmit FIFO not full.
pub const USR_TFNF: u32 = 1 << 1;
/// Transmit FIFO empty.
pub const USR_TFE: u32 = 1 << 2;
/// Receive FIFO not empty.
pub const USR_RFNE: u32 = 1 << 3;
/// Receive FIFO full.
pub const USR_RFF: u32 = 1 << 4;

/// `CPR`: 32-bit APB, THRE mode, additional features, FIFO access, FIFO
/// status, shadows, encoded parameters, DMA extras, a 16-deep FIFO `[?]`.
const CPR_VALUE: u32 = 0x0001_3f32;
/// `UCV` `[?]`: version 4.02a, the first with `DLF`.
const UCV_VALUE: u32 = 0x3430_322a;
/// `CTR`: the DesignWare UART's component type.
const CTR_VALUE: u32 = 0x4457_0110;

/// `MCR.LOOP`.
const MCR_LOOP: u8 = 0x10;
/// `FCR.DMAM`.
const FCR_DMAM: u8 = 0x08;

/// "No event".
const NEVER: u64 = u64::MAX;

/// The line lock is taken before the 16550's own (a `DEVICE` lock), so it
/// ranks just below it.
const LINE_RANK: LockRank = LockRank::new(0x4f00);

/// What this class keeps beside the 16550: the line's time and the
/// DesignWare registers that are only storage.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct Line {
    /// The character in the shift register, and when its last stop bit
    /// ends.
    shift: Option<u8>,
    shift_end: u64,
    /// The earliest tick the host's next character can have arrived.
    rx_at: u64,
    /// The last tick a character entered or left the receive FIFO: the
    /// timeout counts from it.
    quiet: u64,
    /// The tick the block has been advanced to.
    tick: u64,
    dlf: u32,
    htx: u32,
    far: u32,
    /// `LPDLL`, `LPDLH`, `TCR`, `DE_EN`, `RE_EN`, `DET`, `TAT`, `RAR`,
    /// `TAR`, `LCR_EXT`: stored, not acted on.
    store: [u32; 10],
}

/// The masks of [`Line::store`], in its order.
const STORE: [(u64, u32); 10] = [
    (LPDLL, 0xff),
    (LPDLH, 0xff),
    (TCR, 0x1f),
    (DE_EN, 1),
    (RE_EN, 1),
    (DET, 0x00ff_00ff),
    (TAT, 0xffff_ffff),
    (RAR, 0xff),
    (TAR, 0xff),
    (LCR_EXT, 0xf),
];

/// Frame and bit times from the 16550's configuration and `DLF`.
fn bit_ticks(levels: &Levels, dlf: u32) -> u64 {
    if levels.divisor == 0 {
        return 0;
    }
    16 * u64::from(levels.divisor) + u64::from(dlf & 0xf)
}

/// One frame, in ticks: start, data, parity, stop bits.
fn frame_ticks(levels: &Levels, dlf: u32) -> u64 {
    let data = 5 + u64::from(levels.lcr & 3);
    let parity = u64::from(levels.lcr >> 3 & 1);
    // In half bits: one and a half stop bits for a five-bit character.
    let stop_halves = match (levels.lcr & 4 != 0, data) {
        (false, _) => 2,
        (true, 5) => 3,
        (true, _) => 4,
    };
    let halves = 2 * (1 + data + parity) + stop_halves;
    (halves * bit_ticks(levels, dlf)).div_ceil(2)
}

/// The block: the 16550, the line, and the outputs.
struct Shared {
    chip: Uart16550,
    line: Mutex<Line>,
    port: Arc<dyn CharDevice>,
    port_name: String,
    reqs: Mutex<[Option<WireSource>; 2]>,
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("K210Uart");
        s.field("port", &self.port_name);
        match self.line.try_lock() {
            Some(line) => s.field("line", &*line),
            None => s.field("line", &"<locked>"),
        };
        s.field("chip", &self.chip).finish()
    }
}

impl Shared {
    /// Run the line up to `now`: finish the frame whose stop bit has gone,
    /// start the next, take what the host sent, and raise the timeout when
    /// its time has come. Holds the line lock; drives nothing.
    fn step(&self, line: &mut Line, now: u64) {
        let levels = self.chip.levels();
        let frame = frame_ticks(&levels, line.dlf);
        let loopback = levels.mcr & MCR_LOOP != 0;
        loop {
            let mut start = now;
            if let Some(byte) = line.shift {
                if line.shift_end > now {
                    break;
                }
                if loopback {
                    self.chip.receive_byte(byte);
                    line.quiet = line.shift_end;
                } else if !self.port.write_byte(byte) {
                    // Back pressure: the shift register holds until the host
                    // takes the byte, as `uart.ns16550`'s holding register
                    // does.
                    break;
                }
                line.shift = None;
                self.chip.tx_done();
                start = line.shift_end;
            }
            if line.htx & 1 != 0 {
                break;
            }
            let Some(byte) = self.chip.tx_pop() else {
                break;
            };
            line.shift = Some(byte);
            line.shift_end = start.saturating_add(frame);
        }
        if !loopback {
            loop {
                let levels = self.chip.levels();
                if line.rx_at > now || levels.rx >= levels.depth {
                    break;
                }
                let Some(byte) = self.port.read_byte() else {
                    break;
                };
                self.chip.receive_byte(byte);
                line.rx_at = now.saturating_add(frame);
                line.quiet = now;
                if frame == 0 {
                    continue;
                }
            }
        }
        let levels = self.chip.levels();
        if levels.rx > 0 && !levels.timeout && line.quiet.saturating_add(4 * frame) <= now {
            self.chip.raise_timeout();
        }
        line.tick = line.tick.max(now);
    }

    /// The next tick something happens on its own, or [`NEVER`].
    fn next_event(&self, line: &Line) -> u64 {
        let levels = self.chip.levels();
        let frame = frame_ticks(&levels, line.dlf);
        let mut next = match line.shift {
            Some(_) if line.shift_end > line.tick => line.shift_end,
            _ => NEVER,
        };
        if levels.mcr & MCR_LOOP == 0
            && levels.rx < levels.depth
            && line.rx_at > line.tick
            && self.port.input_pending() != Some(false)
        {
            next = next.min(line.rx_at);
        }
        let timeout = line.quiet.saturating_add(4 * frame);
        if levels.rx > 0 && !levels.timeout && timeout > line.tick {
            next = next.min(timeout);
        }
        next
    }

    /// Catch the line up to `now`, publish, and drive the outputs. Called
    /// with no lock held.
    fn settle(&self, now: Option<u64>) {
        {
            let mut line = self.line.lock();
            let now = now.unwrap_or(line.tick);
            self.step(&mut line, now);
            self.tick.store(line.tick, Ordering::Relaxed);
            let next = self.next_event(&line);
            self.next_event.store(
                if next == NEVER {
                    NEVER
                } else {
                    next.max(line.tick.saturating_add(1))
                },
                Ordering::Relaxed,
            );
        }
        self.chip.refresh_irq();
        let levels = self.chip.levels();
        let mode1 = levels.fcr & FCR_DMAM != 0 && levels.fcr & FCR_FIFOE != 0;
        let (tx, rx) = if mode1 {
            (
                levels.tx <= levels.tx_threshold,
                levels.rx >= levels.rx_trigger || (levels.rx > 0 && levels.timeout),
            )
        } else {
            (levels.tx == 0, levels.rx > 0)
        };
        let reqs = self.reqs.lock().clone();
        for (pin, level) in reqs.into_iter().zip([tx, rx]) {
            if let Some(pin) = pin {
                pin.set(Level::from_bool(level));
            }
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NEVER => None,
            at => Some(at),
        }
    }

    fn advance_to(&self, tick: u64) {
        {
            let mut line = self.line.lock();
            if tick <= line.tick {
                return;
            }
            // Each frame end, host character and timeout at its own tick.
            loop {
                let next = self.next_event(&line);
                if next > tick {
                    break;
                }
                self.step(&mut line, next);
            }
        }
        self.settle(Some(tick));
    }

    fn read_reg(&self, offset: u64, debug: bool) -> u32 {
        let levels = self.chip.levels();
        let line = self.line.lock().clone();
        let dlab = levels.lcr & 0x80 != 0;
        let rbr = (offset == 0 && !dlab) || (SRBR_FIRST..=SRBR_LAST).contains(&offset);
        let value = match offset {
            0x00..=0x1c => u32::from(self.chip.read_index((offset >> 2) as u8, debug)),
            SRBR_FIRST..=SRBR_LAST => u32::from(self.chip.read_rbr(debug)),
            FAR => line.far,
            USR => {
                let mut usr = 0;
                if levels.shifting || levels.tx > 0 {
                    usr |= USR_BUSY;
                }
                if levels.tx < levels.depth {
                    usr |= USR_TFNF;
                }
                if levels.tx == 0 {
                    usr |= USR_TFE;
                }
                if levels.rx > 0 {
                    usr |= USR_RFNE;
                }
                if levels.rx >= levels.depth {
                    usr |= USR_RFF;
                }
                usr
            }
            TFL => levels.tx as u32,
            RFL => levels.rx as u32,
            SRTS => u32::from(levels.mcr >> 1 & 1),
            SBCR => u32::from(levels.lcr >> 6 & 1),
            SDMAM => u32::from(levels.fcr >> 3 & 1),
            SFE => u32::from(levels.fcr & 1),
            SRT => u32::from(levels.fcr >> 6),
            STET => u32::from(levels.fcr >> 4 & 3),
            HTX => line.htx,
            DLF => line.dlf,
            CPR => CPR_VALUE,
            UCV => UCV_VALUE,
            CTR => CTR_VALUE,
            _ => STORE
                .iter()
                .position(|(at, _)| *at == offset)
                .map_or(0, |i| line.store[i]),
        };
        if rbr && !debug {
            // A read restarts the timeout's count.
            let mut line = self.line.lock();
            line.quiet = line.tick;
        }
        value
    }

    fn write_reg(&self, offset: u64, value: u32) {
        let byte = value as u8;
        match offset {
            0x00..=0x1c => self.chip.write_index((offset >> 2) as u8, byte),
            SRBR_FIRST..=SRBR_LAST => self.chip.write_thr(byte),
            FAR => self.line.lock().far = value & 1,
            SRR => {
                let (all, rx, tx) = (value & 1 != 0, value & 2 != 0, value & 4 != 0);
                if all {
                    let mut line = self.line.lock();
                    *line = Line {
                        tick: line.tick,
                        rx_at: line.tick,
                        quiet: line.tick,
                        ..Line::default()
                    };
                }
                self.chip.soft_reset(all, rx, tx);
            }
            SRTS => self.chip.set_fields((0, 0), (0x02, byte << 1), (0, 0)),
            SBCR => self.chip.set_fields((0, 0), (0, 0), (0x40, byte << 6)),
            SDMAM => self.chip.set_fields((FCR_DMAM, byte << 3), (0, 0), (0, 0)),
            SFE => self.chip.write_fcr_fifoe(value & 1 != 0),
            SRT => self.chip.set_fields((0xc0, byte << 6), (0, 0), (0, 0)),
            STET => self.chip.set_fields((0x30, byte << 4), (0, 0), (0, 0)),
            HTX => self.line.lock().htx = value & 1,
            DLF => self.line.lock().dlf = value & 0xf,
            _ => {
                if let Some(i) = STORE.iter().position(|(at, _)| *at == offset) {
                    self.line.lock().store[i] = value & STORE[i].1;
                }
            }
        }
    }
}

impl MemOps for Shared {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            dst.copy_from_slice(&self.read_reg(offset, true).to_le_bytes());
            return Ok(());
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let value = self.read_reg(offset, false);
        // A read that made room lets the host's next character in.
        self.settle(None);
        self.lazy.settle(self.next_event_tick());
        dst.copy_from_slice(&value.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A character queued, a FIFO reset, an interrupt enabled: none of
            // it can be made harmless.
            return Err(BusError::BadAccess);
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        self.write_reg(offset, u32::from_le_bytes([src[0], src[1], src[2], src[3]]));
        self.settle(None);
        self.lazy.settle(self.next_event_tick());
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// One of the K210's DesignWare UARTs.
#[derive(Debug)]
pub struct Uart {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl Uart {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property or one of the wrong kind.
    pub fn new(props: &Props) -> Result<Uart> {
        let mut r = props.reader();
        let port_name = r.or("port", String::from(DEFAULT_PORT))?;
        r.finish()?;
        Ok(Uart::with_port(
            ports::attach(props, &port_name)?,
            port_name,
        ))
    }

    /// Build one against a character device the caller already has.
    #[must_use]
    pub fn with_port(port: Arc<dyn CharDevice>, port_name: String) -> Uart {
        // The 16550 never sees the port: timed, this class is the host's end
        // of its line.
        let chip = Uart16550::with_port(Arc::new(NoPort), port_name.clone(), 0);
        chip.set_timed(true, true);
        let shared = Arc::new(Shared {
            chip,
            line: Mutex::with_rank(LINE_RANK, Line::default()),
            port,
            port_name,
            reqs: Mutex::with_rank(LockRank::WIRE, [None, None]),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: LazyLink::new(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&shared) as Arc<dyn MemOps>,
        ));
        Uart { shared, region }
    }

    /// The name of the character port this UART is attached to.
    #[must_use]
    pub fn port_name(&self) -> &str {
        &self.shared.port_name
    }
}

/// The port the 16550 inside is given: timed, it neither sends nor takes.
#[derive(Debug)]
struct NoPort;

impl CharDevice for NoPort {
    fn read(&self, _dst: &mut [u8]) -> usize {
        0
    }

    fn write(&self, _src: &[u8]) -> usize {
        0
    }
}

/// The `k210.uart` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Kendryte K210 UART1-3: a DW_apb_uart (the tree's 16550, timed, with the \
              DesignWare registers), frames timed by DLH/DLL/DLF on its APB clock, on a \
              character port",
    properties: &[PropertySpec {
        name: "port",
        kind: ValueKind::Str,
        required: false,
        summary: "the character port to attach to, by name (default \"console\")",
    }],
    construct: |props| Ok(Box::new(Uart::new(props)?)),
};

impl Device for Uart {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        Device::reset(&self.shared.chip, kind);
        {
            let mut line = self.shared.line.lock();
            *line = Line {
                tick: line.tick,
                rx_at: line.tick,
                quiet: line.tick,
                ..Line::default()
            };
        }
        self.shared.settle(None);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            IRQ_PIN => Device::connect(&self.shared.chip, "irq", source)?,
            TX_REQ_PIN => self.shared.reqs.lock()[0] = Some(source),
            RX_REQ_PIN => self.shared.reqs.lock()[1] = Some(source),
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!(
                        "the UART drives `{IRQ_PIN}`, `{TX_REQ_PIN}` and `{RX_REQ_PIN}`"
                    ),
                });
            }
        }
        self.shared.settle(None);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if matches!(port, IRQ_PIN | TX_REQ_PIN | RX_REQ_PIN) {
            self.shared.settle(None);
        }
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.lazy.attach(handle);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        self.shared.chip.save_timed(w)?;
        let line = self.shared.line.lock().clone();
        w.write_bool(line.shift.is_some())?;
        w.write_u8(line.shift.unwrap_or(0))?;
        for at in [line.shift_end, line.rx_at, line.quiet, line.tick] {
            w.write_u64(at)?;
        }
        for word in [line.dlf, line.htx, line.far] {
            w.write_u32(word)?;
        }
        for word in line.store {
            w.write_u32(word)?;
        }
        Ok(())
        // The port's queues are the host's, not the machine's.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.shared.chip.load_timed(r)?;
        let shifting = r.read_bool()?;
        let byte = r.read_u8()?;
        let mut line = Line {
            shift: shifting.then_some(byte),
            shift_end: r.read_u64()?,
            rx_at: r.read_u64()?,
            quiet: r.read_u64()?,
            tick: r.read_u64()?,
            dlf: r.read_u32()? & 0xf,
            htx: r.read_u32()? & 1,
            far: r.read_u32()? & 1,
            store: [0; 10],
        };
        for (i, word) in line.store.iter_mut().enumerate() {
            *word = r.read_u32()? & STORE[i].1;
        }
        *self.shared.line.lock() = line;
        self.shared.settle(None);
        Ok(())
    }
}

impl Instance for Uart {}

/// Add this module's classes to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this module's classes into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Uart::new(props)?)))
}

/// What the validator should know about this module's classes.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("port", ValueKind::Str))
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out)
            .port(TX_REQ_PIN, PortDir::Out)
            .port(RX_REQ_PIN, PortDir::Out),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::sync::AtomicU32;
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
    use crate::host::chardev::CharPort;

    const RBR: u64 = 0x00;
    const IER: u64 = 0x04;
    const IIR: u64 = 0x08;
    const LCR: u64 = 0x0c;
    const MCR: u64 = 0x10;
    const LSR: u64 = 0x14;
    const SCR: u64 = 0x1c;

    fn wired() -> (Uart, Arc<CharPort>) {
        let port = Arc::new(CharPort::new());
        let uart = Uart::with_port(Arc::clone(&port) as Arc<dyn CharDevice>, "test".into());
        (uart, port)
    }

    fn rd(u: &Uart, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        u.shared.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn wr(u: &Uart, offset: u64, value: u32) {
        u.shared
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(u: &Uart, ticks: u64) {
        let now = Device::current_tick(u);
        Device::advance_to(u, now + ticks);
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

    fn probe(u: &Uart, pin: &str) -> Arc<Probe> {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        u.connect(pin, WireSource::new(wire, id)).unwrap();
        probe
    }

    /// The SDK's `uart_configure(channel, baud, 8, STOP_1, PARITY_NONE)`
    /// with `freq / baud` = 37: DLH 0, DLL 2, DLF 5 — a 37-tick bit, a
    /// 370-tick frame.
    fn configure(u: &Uart) {
        let divisor = 37u32;
        let dlh = divisor >> 12;
        let dll = (divisor - (dlh << 12)) / 16;
        let dlf = divisor - (dlh << 12) - dll * 16;
        wr(u, LCR, rd(u, LCR) | 0x80);
        wr(u, IER, dlh);
        wr(u, RBR, dll);
        wr(u, DLF, dlf);
        wr(u, LCR, 0);
        wr(u, LCR, 3);
        wr(u, LCR, rd(u, LCR) & !0x80);
        wr(u, IER, rd(u, IER) | 0x80);
        // RT = 1 character, TET = half, DMA mode 1, FIFOs on.
        wr(u, IIR, 0x3 << 4 | 1 << 3 | 1);
    }

    #[test]
    fn the_sdk_configuration_times_frames_from_dll_and_dlf() {
        let (u, port) = wired();
        configure(&u);
        assert_eq!(rd(&u, DLF), 5);
        // uart_channel_putc: wait while LSR bit 5 (FIFO full, PTIME), write.
        for b in b"ok" {
            assert_eq!(rd(&u, LSR) & 0x20, 0);
            wr(&u, RBR, u32::from(*b));
        }
        assert_eq!(rd(&u, USR) & USR_BUSY, USR_BUSY);
        assert_eq!(rd(&u, TFL), 1, "one in the shift register, one in the FIFO");
        tick(&u, 369);
        assert!(port.drain().is_empty());
        tick(&u, 1);
        assert_eq!(port.drain(), b"o");
        tick(&u, 370);
        assert_eq!(port.drain(), b"k");
        assert_eq!(rd(&u, LSR) & 0x40, 0x40, "TEMT");
        assert_eq!(rd(&u, USR), USR_TFNF | USR_TFE);
        // Parity and two stop bits make the frame twelve bits.
        wr(&u, LCR, 3 | 4 | 8);
        wr(&u, RBR, u32::from(b'!'));
        tick(&u, 12 * 37 - 1);
        assert!(port.drain().is_empty());
        tick(&u, 1);
        assert_eq!(port.drain(), b"!");
    }

    #[test]
    fn ptime_makes_thre_mean_full_and_usr_follows_the_fifo() {
        let (u, _port) = wired();
        configure(&u);
        wr(&u, HTX, 1);
        for b in 0..16u32 {
            assert_eq!(rd(&u, USR) & USR_TFNF, USR_TFNF);
            wr(&u, RBR, b);
        }
        assert_eq!(rd(&u, LSR) & 0x20, 0x20, "THRE reads full under PTIME");
        assert_eq!(rd(&u, USR) & (USR_TFNF | USR_TFE), 0);
        assert_eq!(rd(&u, TFL), 16);
        // Without PTIME it is the classic "holding register empty".
        wr(&u, IER, 0);
        assert_eq!(rd(&u, LSR) & 0x20, 0);
        wr(&u, SRR, 4);
        assert_eq!(rd(&u, LSR) & 0x60, 0x60);
    }

    #[test]
    fn the_thre_interrupt_follows_the_tet_threshold() {
        let (u, _port) = wired();
        let irq = probe(&u, IRQ_PIN);
        configure(&u);
        for b in 0..12u32 {
            wr(&u, RBR, b);
        }
        // One shifting, eleven queued: above the threshold of eight.
        wr(&u, IER, 0x80 | 0x02);
        assert_eq!(irq.level.load(Ordering::Relaxed), 0);
        tick(&u, 3 * 370);
        assert_eq!(irq.level.load(Ordering::Relaxed), 1, "down to eight");
        assert_eq!(rd(&u, IIR) & 0xf, 2);
        assert_eq!(
            irq.level.load(Ordering::Relaxed),
            0,
            "reading IIR acknowledges"
        );
    }

    #[test]
    fn the_host_is_received_with_trigger_levels_and_the_timeout() {
        let (u, port) = wired();
        let irq = probe(&u, IRQ_PIN);
        configure(&u);
        // RT = a quarter (four characters).
        wr(&u, SRT, 1);
        assert_eq!(rd(&u, SRT), 1);
        wr(&u, IER, 0x01);
        port.feed(b"abc");
        // The first is taken where the block is next caught up, the rest a
        // frame apart.
        tick(&u, 1);
        assert_eq!(rd(&u, RFL), 1);
        tick(&u, 2 * 370);
        assert_eq!(rd(&u, RFL), 3);
        assert_eq!(irq.level.load(Ordering::Relaxed), 0, "below the trigger");
        tick(&u, 4 * 370);
        assert_eq!(irq.level.load(Ordering::Relaxed), 1);
        assert_eq!(rd(&u, IIR) & 0xf, 0xc, "character timeout");
        assert_eq!(rd(&u, LSR) & 1, 1);
        assert_eq!(rd(&u, RBR), u32::from(b'a'));
        assert_eq!(rd(&u, IIR) & 0xf, 1, "a read clears it");
        assert_eq!(rd(&u, SRBR_FIRST + 8), u32::from(b'b'), "SRBR ignores DLAB");
        assert_eq!(rd(&u, RBR), u32::from(b'c'));
        assert_eq!(rd(&u, USR) & USR_RFNE, 0);
        // Four at once reach the trigger.
        port.feed(b"wxyz");
        tick(&u, 1);
        tick(&u, 3 * 370);
        assert_eq!(rd(&u, IIR) & 0xf, 4);
    }

    #[test]
    fn loopback_receives_what_is_sent_and_the_scratch_register_holds() {
        let (u, port) = wired();
        configure(&u);
        wr(&u, SCR, 0x5a);
        assert_eq!(rd(&u, SCR), 0x5a);
        wr(&u, MCR, u32::from(MCR_LOOP));
        port.feed(b"h");
        wr(&u, RBR, u32::from(b'L'));
        tick(&u, 370);
        assert!(port.drain().is_empty());
        assert_eq!(
            rd(&u, RBR),
            u32::from(b'L'),
            "and the host was not listened to"
        );
        assert_eq!(rd(&u, LSR) & 1, 0);
    }

    #[test]
    fn dma_requests_follow_the_fifos() {
        let (u, port) = wired();
        let tx = probe(&u, TX_REQ_PIN);
        let rx = probe(&u, RX_REQ_PIN);
        configure(&u);
        assert_eq!(tx.level.load(Ordering::Relaxed), 1);
        assert_eq!(rx.level.load(Ordering::Relaxed), 0);
        for b in 0..10u32 {
            wr(&u, RBR, b);
        }
        assert_eq!(
            tx.level.load(Ordering::Relaxed),
            0,
            "nine queued, above half"
        );
        port.feed(b"r");
        tick(&u, 370);
        assert_eq!(rx.level.load(Ordering::Relaxed), 1);
        assert_eq!(tx.level.load(Ordering::Relaxed), 1, "eight queued");
        rd(&u, RBR);
        assert_eq!(rx.level.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn a_debug_read_pops_nothing_and_a_debug_write_is_refused() {
        let (u, port) = wired();
        configure(&u);
        port.feed(b"k");
        tick(&u, 370);
        let mut b = [0u8; 4];
        u.shared.read(RBR, &mut b, MemAttrs::DEBUG).unwrap();
        assert_eq!(b[0], b'k');
        u.shared.read(IIR, &mut b, MemAttrs::DEBUG).unwrap();
        assert_eq!(rd(&u, RFL), 1, "still there");
        assert!(u.shared.write(RBR, &[1, 0, 0, 0], MemAttrs::DEBUG).is_err());
        assert!(
            u.shared
                .read(RBR, &mut [0u8; 1], MemAttrs::DEFAULT)
                .is_err()
        );
    }

    #[test]
    fn a_snapshot_round_trips_with_a_frame_on_the_wire() {
        let (saved, port) = wired();
        configure(&saved);
        wr(&saved, TCR, 0x1f);
        wr(&saved, HTX, 0);
        for b in b"abc" {
            wr(&saved, RBR, u32::from(*b));
        }
        port.feed(b"q");
        tick(&saved, 100);
        let (restored, other) = wired();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = saved.shared.line.lock().clone();
        assert_eq!(before, *restored.shared.line.lock());
        assert_eq!(saved.shared.chip.levels(), restored.shared.chip.levels());
        for offset in (0..0x100).step_by(4).filter(|o| *o != RBR && *o != IIR) {
            let mut a = [0u8; 4];
            let mut b = [0u8; 4];
            saved.shared.read(offset, &mut a, MemAttrs::DEBUG).unwrap();
            restored
                .shared
                .read(offset, &mut b, MemAttrs::DEBUG)
                .unwrap();
            assert_eq!(a, b, "register {offset:#x}");
        }
        tick(&restored, 270);
        assert_eq!(other.drain(), b"a", "the frame finishes where it was");
    }

    #[test]
    fn the_component_registers_identify_a_designware_uart() {
        let (u, _port) = wired();
        assert_eq!(rd(&u, CTR), CTR_VALUE);
        assert_eq!(rd(&u, IIR) & 0xf, 1);
        assert!(Uart::new(&Props::new().with("prot", "x")).is_err());
    }
}
