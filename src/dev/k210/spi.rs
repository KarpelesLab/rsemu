//! The K210's SPI masters: SPI0, SPI1 and SPI3, Synopsys DW_apb_ssi.
//!
//! Three instances of one DesignWare block at `0x5200_0000`, `0x5300_0000`
//! and `0x5400_0000` (SDK `platform.h`), each the master of a named
//! [`crate::bus::spi`] bus. SPI3 is the one the boot flash hangs off; SPI0
//! drives the LCD on the Maix boards in octal mode; SPI1 is usually the SD
//! card. (SPI2 is the slave controller and is not this class.)
//!
//! ```text
//! object spi0 "k210.spi" { index = 0, bus = "spi0", clock = clk_spi0 }
//! map mem 0x52000000 size 0x1000 = spi0
//! wire spi0.irq -> plic.irq1
//! wire spi0.tx-req -> sysctl.dma-req1     # SSI0_TX_REQ
//! ```
//!
//! # Two layouts of `ctrlr0`
//!
//! SPI0 and SPI1 are an older revision of the block than SPI3, and their
//! `ctrlr0` fields sit in different places. The SDK's `spi.c` says so in every
//! function that touches the register — `spi_init`, `spi_set_tmod`,
//! `spi_get_frame_format`, the send and receive paths — and that is where
//! these shifts come from:
//!
//! | Field | SPI0, SPI1 | SPI3 |
//! | --- | --- | --- |
//! | frame size − 1 (`DFS_32` / `DFS`) | bits 16–20 | bits 0–4 |
//! | `SCPH`, `SCPOL` (work mode) | bits 6, 7 | bits 8, 9 |
//! | `TMOD` | bits 8–9 | bits 10–11 |
//! | `SPI_FRF` (standard/dual/quad/octal) | bits 21–22 | bits 22–23 |
//!
//! `index` (0, 1 or 3) picks the layout. The two are the DW_apb_ssi 3.x and
//! the DWC_ssi register maps of the Synopsys databooks.
//!
//! # Registers (SDK `spi.h`, `spi_t`)
//!
//! | Offset | Name | Reset | |
//! | --- | --- | --- | --- |
//! | `0x00` | `ctrlr0` | `0x0007_0000` / `0x0000_0007` `[?]` | see above; written only while disabled |
//! | `0x04` | `ctrlr1` | `0` | `NDF`: frames to receive − 1; written only while disabled |
//! | `0x08` | `ssienr` | `0` | enable; clearing it empties both FIFOs and ends a transfer |
//! | `0x0c` | `mwcr` | `0` | Microwire control, storage |
//! | `0x10` | `ser` | `0` | the four slave selects |
//! | `0x14` | `baudr` | `0` | `SCKDV`: a bit takes that many block clocks (bit 0 ignored) |
//! | `0x18`, `0x1c` | `txftlr`, `rxftlr` | `0` | interrupt thresholds |
//! | `0x20`, `0x24` | `txflr`, `rxflr` | `0` | FIFO levels |
//! | `0x28` | `sr` | `0x06` | `BUSY`, `TFNF`, `TFE`, `RFNE`, `RFF` |
//! | `0x2c` | `imr` | `0x3f` | interrupt mask, one = enabled |
//! | `0x30`, `0x34` | `isr`, `risr` | | masked and raw interrupt status |
//! | `0x38`…`0x48` | `txoicr`, `rxoicr`, `rxuicr`, `msticr`, `icr` | | read to clear |
//! | `0x4c` | `dmacr` | `0` | `RDMAE` (bit 0), `TDMAE` (bit 1) |
//! | `0x50`, `0x54` | `dmatdlr`, `dmardlr` | `0` | DMA request levels |
//! | `0x58`, `0x5c` | `idr`, `ssic_version_id` | `[?]` | identification |
//! | `0x60`…`0xec` | `dr[0..36]` | | every one of the 36 is the FIFO |
//! | `0xf0` | `rx_sample_delay` | `0` | storage; written only while disabled |
//! | `0xf4` | `spi_ctrlr0` | `0` | enhanced formats: `TRANS_TYPE`, `ADDR_L`, `INST_L`, `WAIT_CYCLES` |
//! | `0xfc`…`0x114` | the XIP registers | `0` | `xip_mode_bits`, `xip_incr_inst`, `xip_ctrl`, `xip_ser` drive an XIP read (below); the rest storage; `xrxoicr` reads zero |
//! | `0x118` | `endian` | `0` | storage `[?]` |
//!
//! Both FIFOs are 32 entries of 32 bits: the SDK's send loops compute room as
//! `32 - txflr`. Writes must be 32 bits wide; reads may be narrower, and a
//! narrow read of `dr` pops a whole entry.
//!
//! # A transfer
//!
//! With the block enabled and a bit set in `ser`, a transfer **starts** when
//! the TX FIFO holds a word — in receive-only mode the word is a dummy that
//! is discarded (the SDK writes `0xffffffff`) — or, in an enhanced format,
//! once the instruction and address entries are in the FIFO (none are needed
//! when `spi_ctrlr0` asks for neither). The chip select of the lowest set
//! `ser` bit is asserted on the bus for the whole transfer and released when
//! it ends. Then, by `TMOD`:
//!
//! * **transmit and receive** (0): each TX word goes out, each answer goes
//!   into the RX FIFO, until the TX FIFO runs dry.
//! * **transmit only** (1): the same, the answers dropped.
//! * **receive only** (2): `NDF + 1` frames are clocked with MOSI held high
//!   (all ones, which is what an SD card wants to see), the answers kept.
//! * **EEPROM read** (3): the TX FIFO goes out with the answers dropped, and
//!   when it is empty, `NDF + 1` frames are received as in receive-only.
//!
//! A transfer ends when there is nothing more to send or receive. DW_apb_ssi
//! drops the select when the TX FIFO empties, and so does this model: a
//! firmware that cannot keep the FIFO fed sees its frame split, as on the
//! part.
//!
//! **Enhanced formats** (`SPI_FRF` dual, quad, octal) follow the databook's
//! "enhanced SPI" sequence: the first TX entry is the instruction
//! (`INST_L` = 0, 4, 8 or 16 bits), the next the address (`ADDR_L` × 4
//! bits), then `WAIT_CYCLES` dummy clocks, then data — sent from the FIFO in
//! transmit mode, or `NDF + 1` frames received in receive and EEPROM mode.
//! `TRANS_TYPE` 0 sends the instruction and address on one line, 1 the
//! address on the data lines, 2 both. The dummy clocks are given to the
//! slave as dummy bits at the address phase's width — eight clocks after a
//! one-line address are one byte, six after a four-line one three — which is
//! the conversion `flash.spinor` (`src/dev/flash/spinor.rs`) documents, so
//! a quad read `6Bh` (instruction 8, address 24, eight wait cycles) lands on
//! the data exactly. An octal transmit with `INST_L = 0` is the Maix LCD
//! path: each 8-bit frame is one strobe of the 8080-style bus and reaches the
//! panel as the same byte a plain SPI write would have carried.
//!
//! Every phase goes to the slave with the [`Lines`] it was clocked on
//! ([`SpiBus::transfer_wide`]). A frame wider than the slave's own word — a
//! 32-bit frame to an 8-bit flash — is split into the slave's words, most
//! significant first, which is the order the bits leave on the wire.
//!
//! # Time
//!
//! The object's `clock` is the block's own (`clk_spi0`…), and a phase costs
//! its clocks on the wire — `bits / lines`, rounded up, plus the wait cycles
//! — times `SCKDV` (`baudr` with bit 0 cleared; zero or one is counted as two
//! so a frame always ends `[?]`). As in `rp.spi`, the **exchange with the
//! slave happens when a frame starts** and the received word enters the RX
//! FIFO when it ends; `BUSY` is set in between, and the next frame starts
//! exactly where the last ended. Each frame end is a scheduler event of this
//! lazily advanced device, so firmware polling `sr` sees the transfer take
//! the time it takes, and a FIFO only fills because frames are slow.
//!
//! A transfer a register write starts is timed **from where the writer
//! stands** (`LazyHandle::writer_tick`), and the block asks for read views
//! (`LazyHandle::read_at_readers`), so its frame ends are events the
//! writer's round stops at even on a board whose harts share a crystal.
//! That is what lets a DMA channel keep up: each frame end closes a round,
//! and the [`k210.dmac`](super::dmac) answers the `rx-req` that frame raised
//! at that close, before the next frame lands. Without it the processor that
//! wrote `ser` ran out its whole round, and the round's close then walked the
//! block through every frame it held in one go — the DMAC saw none of them
//! until the RX FIFO had overflowed (issue #166, MaixPy's 4096-frame quad
//! flash read).
//!
//! That choice is also what keeps a `D/CX` line in order. On the Maix boards
//! the panel's `D/CX` is a GPIOHS pin, which firmware moves between FIFO
//! pushes. A byte reaches the panel at the start of its frame, and a frame
//! start is either a register access to this block or the end of the frame
//! before — an event, which ends the processor's round. So a GPIOHS write
//! made after a frame started (in guest time) comes after that byte, and one
//! made before it comes before, which is the panel's view on the silicon.
//! (The panel's `dc` pin needs no catch-up through
//! [`SpiUpstream`](crate::bus::spi::SpiUpstream): that seam is for wired
//! links, which deliver frames late; this link delivers every frame at its
//! instant.)
//!
//! # Interrupts and DMA requests
//!
//! `irq` is `isr != 0` (`risr & imr`). Raw status: `TXE` while the TX FIFO
//! is at or below `txftlr`, `RXF` while the RX FIFO holds more than
//! `rxftlr` — both only while the block is enabled `[?]`, so a disabled
//! block with the reset mask drives no interrupt — and the latched `TXO`
//! (a push to a full TX FIFO, which is dropped), `RXU` (a pop of an empty RX
//! FIFO, which reads zero) and `RXO` (a frame received into a full RX FIFO,
//! which is dropped). `MST` never sets: there is no other master. The clear
//! registers clear on a read that is not a debugger's.
//!
//! `tx-req` is high while enabled, `TDMAE` set and the TX FIFO at or below
//! `dmatdlr`; `rx-req` while enabled, `RDMAE` set and the RX FIFO above
//! `dmardlr` — the DesignWare handshake's request levels, wired to the
//! sysctl's DMA selector or straight to a [`k210.dmac`](super::dmac)
//! `reqN`.
//!
//! # XIP
//!
//! Region `window` is the block's whole 16 MiB: its registers at the foot,
//! and while the `xip` input is high — the sysctl's `peri.spiN_xip_en`, wired
//! `sysctl.xip-spi3 -> spi3.xip` — every read anywhere in it is an **XIP
//! read** of the serial memory at that offset (the K210's SPI3 window is
//! `0x5400_0000`…`0x54FF_FFFF`; Kboot reads its second stage at
//! `SPI3_BASE_ADDR + 0x1005`). Each read is one transfer, as `xip_ctrl`
//! (DWC_ssi databook) describes it: the slave `xip_ser` names selected, the
//! instruction `xip_incr_inst` (`INST_L` bits, when `INST_EN`), the address
//! (`ADDR_L` × 4 bits), the mode bits `xip_mode_bits` (`XIP_MBL` bits, when
//! `MD_BITS_EN`), `WAIT_CYCLES` dummy clocks, then the bytes asked for, on
//! the lines `FRF` and `TRANS_TYPE` give, then the select released. The
//! data frame is the access's size (`DFS_HC` clear), at most 32 bits, and
//! like any frame it leaves the wire most significant bit first, so a
//! halfword or word read sees the flash's bytes in big-endian order — what
//! Kboot's `flash2uint32` ("8-bit Flash pointer is used, so the byte order
//! must be swapped") and its configuration sector's word reads both assume;
//! a doubleword is two words, the lower address first. Writes
//! still reach the registers. A read while the register interface has a
//! transfer under way is refused, and so is a debugger's read: it would be a
//! transfer the flash takes part in.
//!
//! # Not modelled
//!
//! * Slave mode, Microwire and TI SSP frame formats (`FRF` ≠ 0): every
//!   transfer is a Motorola-format master transfer. `SCPH`/`SCPOL` are
//!   stored; the link is transactional, so they change nothing.
//! * XIP timing, prefetch, continuous transfers (`CONT_XFER_EN`), WRAP
//!   bursts and the XIP time-out: each read is a transfer of its own and
//!   takes no time.
//! * `endian` is storage. The SDK passes it through `spi_init` and nothing
//!   public says what it does to the FIFO `[?]`.
//! * Several `ser` bits: only the lowest is asserted, since a bus has one
//!   select at a time.
//! * Enhanced transmit-and-receive (`TMOD` 0 with `SPI_FRF` ≠ 0) is not a
//!   legal combination in the databook; it transmits.
//!
//! Sources: the Kendryte K210 datasheet (SPI chapter); the Kendryte
//! standalone SDK (Apache-2.0, Copyright 2018 Canaan Inc.) `spi.h` for the
//! register map, `spi.c` for the field positions per instance, the FIFO
//! depth and the order firmware programs things in, `platform.h` and
//! `plic.h` for addresses and interrupt numbers; the Synopsys DW_apb_ssi and
//! DWC_ssi databooks for the transfer modes, status and interrupt bits and
//! the DMA handshake. The reset values marked `[?]` are not in any of them.
//! No emulator source was consulted.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{ChipSelect, Lines, SpiBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::device::SinkPin;
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "k210.spi";
const STATE_VERSION: u32 = 1;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";
/// The transmit DMA request.
pub const TX_REQ_PIN: &str = "tx-req";
/// The receive DMA request.
pub const RX_REQ_PIN: &str = "rx-req";
/// The XIP enable input: the sysctl's `peri.spiN_xip_en`.
pub const XIP_PIN: &str = "xip";

/// The register window a machine maps.
pub const REGION_BYTES: u64 = 0x1000;
/// The whole address window, region `window`: the registers at its foot
/// and, while XIP is enabled, the serial memory read through all of it.
pub const WINDOW_BYTES: u64 = 0x100_0000;
/// Both FIFOs' depth, in entries (SDK `spi.c`: `32 - txflr`).
pub const FIFO_DEPTH: usize = 32;

const CTRLR0: u64 = 0x00;
const CTRLR1: u64 = 0x04;
const SSIENR: u64 = 0x08;
const MWCR: u64 = 0x0c;
const SER: u64 = 0x10;
const BAUDR: u64 = 0x14;
const TXFTLR: u64 = 0x18;
const RXFTLR: u64 = 0x1c;
const TXFLR: u64 = 0x20;
const RXFLR: u64 = 0x24;
const SR: u64 = 0x28;
const IMR: u64 = 0x2c;
const ISR: u64 = 0x30;
const RISR: u64 = 0x34;
const TXOICR: u64 = 0x38;
const RXOICR: u64 = 0x3c;
const RXUICR: u64 = 0x40;
const MSTICR: u64 = 0x44;
const ICR: u64 = 0x48;
const DMACR: u64 = 0x4c;
const DMATDLR: u64 = 0x50;
const DMARDLR: u64 = 0x54;
const IDR: u64 = 0x58;
const VERSION: u64 = 0x5c;
const DR0: u64 = 0x60;
const DR_LAST: u64 = 0xec;
const RX_SAMPLE_DELAY: u64 = 0xf0;
const SPI_CTRLR0: u64 = 0xf4;
const XIP_MODE_BITS: u64 = 0xfc;
const XIP_INCR_INST: u64 = 0x100;
const XIP_WRAP_INST: u64 = 0x104;
const XIP_CTRL: u64 = 0x108;
const XIP_SER: u64 = 0x10c;
const XRXOICR: u64 = 0x110;
const XIP_CNT_TIME_OUT: u64 = 0x114;
const ENDIAN: u64 = 0x118;

/// Where each XIP register sits in `State::xip`.
const XIP_MODE_AT: usize = 0;
const XIP_INCR_AT: usize = 1;
const XIP_CTRL_AT: usize = 3;
const XIP_SER_AT: usize = 4;
/// `xip_ctrl.INST_EN` and `MD_BITS_EN` (DWC_ssi databook).
const XIP_INST_EN: u32 = 1 << 22;
const XIP_MD_BITS_EN: u32 = 1 << 12;

/// The XIP registers, in this order.
const XIP_REGS: [u64; 6] = [
    XIP_MODE_BITS,
    XIP_INCR_INST,
    XIP_WRAP_INST,
    XIP_CTRL,
    XIP_SER,
    XIP_CNT_TIME_OUT,
];

const SR_BUSY: u32 = 1 << 0;
const SR_TFNF: u32 = 1 << 1;
const SR_TFE: u32 = 1 << 2;
const SR_RFNE: u32 = 1 << 3;
const SR_RFF: u32 = 1 << 4;

const INT_TXE: u32 = 1 << 0;
const INT_TXO: u32 = 1 << 1;
const INT_RXU: u32 = 1 << 2;
const INT_RXO: u32 = 1 << 3;
const INT_RXF: u32 = 1 << 4;
const INT_MST: u32 = 1 << 5;
const INT_ALL: u32 = 0x3f;

const DMACR_RDMAE: u32 = 1 << 0;
const DMACR_TDMAE: u32 = 1 << 1;

const TMOD_TR: u32 = 0;
const TMOD_RX: u32 = 2;
const TMOD_EEPROM: u32 = 3;

/// No event pending.
const NEVER: u64 = u64::MAX;

/// Where the `ctrlr0` fields sit on one instance (see the module docs).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Layout {
    dfs_shift: u32,
    tmod_shift: u32,
    frf_shift: u32,
    ctrlr0_reset: u32,
    /// `ssic_version_id`.
    version: u32,
}

/// SPI0 and SPI1: the DW_apb_ssi 3.x map, `DFS_32` at 16 and `SPI_FRF` at 21.
const LAYOUT_APB: Layout = Layout {
    dfs_shift: 16,
    tmod_shift: 8,
    frf_shift: 21,
    // `DFS_32` = 7, an eight-bit frame `[?]`.
    ctrlr0_reset: 0x0007_0000,
    // "3.20*" `[?]`.
    version: 0x3332_302a,
};

/// SPI3: the DWC_ssi map, `DFS` at 0 and `SPI_FRF` at 22.
const LAYOUT_DWC: Layout = Layout {
    dfs_shift: 0,
    tmod_shift: 10,
    frf_shift: 22,
    // `DFS` = 7 `[?]`.
    ctrlr0_reset: 0x0000_0007,
    // "1.01*" `[?]`.
    version: 0x3130_312a,
};

/// `idr` `[?]`: the databooks' configurable default.
const IDR_VALUE: u32 = 0xffff_ffff;

/// A transfer under way.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Xfer {
    /// `TMOD` as it stood when the transfer started.
    tmod: u32,
    /// Whether the frames now are received ones (receive-only, or EEPROM
    /// mode once the TX FIFO has run dry).
    receiving: bool,
    /// Frames still to receive.
    rx_left: u32,
    /// An enhanced format's instruction / address / wait phase is still to
    /// go.
    preamble: bool,
}

/// A frame (or an enhanced preamble) on the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Frame {
    /// The tick its last clock ends on.
    done_at: u64,
    /// Whether its answer goes into the RX FIFO.
    receive: bool,
    /// The answer, once the exchange with the slave has been made.
    rx: Option<u32>,
    /// Which frame this is, so an exchange made with no lock held lands on
    /// the frame it was planned for.
    seq: u64,
}

/// One phase of a frame, as it goes to the slave.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Piece {
    /// How many bits; above 32 only for a dummy phase, whose value is zero.
    bits: u32,
    value: u32,
    lines: Lines,
}

/// Up to three phases: instruction, address, dummy — or one data frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Pieces {
    items: [Option<Piece>; 3],
}

impl Pieces {
    fn push(&mut self, piece: Piece) {
        if let Some(slot) = self.items.iter_mut().find(|p| p.is_none()) {
            *slot = Some(piece);
        }
    }

    /// The clocks the phases take on the wire.
    fn clocks(&self) -> u64 {
        self.items
            .iter()
            .flatten()
            .map(|p| p.lines.cycles(u64::from(p.bits)))
            .sum()
    }
}

/// What the engine does next, worked out under the lock and done without it.
#[derive(Debug)]
enum Step {
    Idle,
    /// A transfer ended; release this select if the bus still has it.
    End(Option<ChipSelect>),
    /// A frame starts: assert `select` first if given, then clock `pieces`.
    Begin {
        select: Option<ChipSelect>,
        pieces: Pieces,
        seq: u64,
    },
}

fn mask(bits: u32) -> u32 {
    if bits >= 32 {
        u32::MAX
    } else {
        (1u32 << bits) - 1
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    ctrlr0: u32,
    ctrlr1: u32,
    enabled: bool,
    mwcr: u32,
    ser: u32,
    baudr: u32,
    txftlr: u32,
    rxftlr: u32,
    imr: u32,
    /// The latched interrupt sources: `TXO`, `RXU`, `RXO`, `MST`.
    latched: u32,
    dmacr: u32,
    dmatdlr: u32,
    dmardlr: u32,
    rx_sample_delay: u32,
    spi_ctrlr0: u32,
    xip: [u32; 6],
    endian: u32,
    tx: VecDeque<u32>,
    rx: VecDeque<u32>,
    xfer: Option<Xfer>,
    frame: Option<Frame>,
    /// The chip select this block holds asserted on its bus.
    held: Option<u8>,
    /// The tick of the block's clock it has been caught up to.
    tick: u64,
    seq: u64,
}

impl State {
    fn power_on(layout: &Layout) -> State {
        State {
            ctrlr0: layout.ctrlr0_reset,
            ctrlr1: 0,
            enabled: false,
            mwcr: 0,
            ser: 0,
            baudr: 0,
            txftlr: 0,
            rxftlr: 0,
            imr: INT_ALL,
            latched: 0,
            dmacr: 0,
            dmatdlr: 0,
            dmardlr: 0,
            rx_sample_delay: 0,
            spi_ctrlr0: 0,
            xip: [0; 6],
            endian: 0,
            tx: VecDeque::with_capacity(FIFO_DEPTH),
            rx: VecDeque::with_capacity(FIFO_DEPTH),
            xfer: None,
            frame: None,
            held: None,
            tick: 0,
            seq: 0,
        }
    }

    fn frame_bits(&self, layout: &Layout) -> u32 {
        // Below four bits is reserved (DW_apb_ssi); the SDK asserts at least
        // four.
        (((self.ctrlr0 >> layout.dfs_shift) & 0x1f) + 1).max(4)
    }

    fn tmod(&self, layout: &Layout) -> u32 {
        (self.ctrlr0 >> layout.tmod_shift) & 3
    }

    fn frf(&self, layout: &Layout) -> u32 {
        (self.ctrlr0 >> layout.frf_shift) & 3
    }

    fn data_lines(&self, layout: &Layout) -> Lines {
        Lines(1 << self.frf(layout))
    }

    /// Block clocks per serial clock.
    fn sckdv(&self) -> u64 {
        u64::from(self.baudr & 0xfffe).max(2)
    }

    fn inst_bits(&self) -> u32 {
        [0, 4, 8, 16][((self.spi_ctrlr0 >> 8) & 3) as usize]
    }

    fn addr_bits(&self) -> u32 {
        ((self.spi_ctrlr0 >> 2) & 0xf) * 4
    }

    fn wait_cycles(&self) -> u32 {
        (self.spi_ctrlr0 >> 11) & 0x1f
    }

    /// TX entries an enhanced transfer takes before its data.
    fn preamble_entries(&self) -> usize {
        usize::from(self.inst_bits() != 0) + usize::from(self.addr_bits() != 0)
    }

    fn risr(&self) -> u32 {
        let mut raw = self.latched;
        if self.enabled {
            if self.tx.len() as u32 <= self.txftlr {
                raw |= INT_TXE;
            }
            if self.rx.len() as u32 > self.rxftlr {
                raw |= INT_RXF;
            }
        }
        raw
    }

    fn sr(&self) -> u32 {
        let mut sr = 0;
        if self.xfer.is_some() || self.frame.is_some() {
            sr |= SR_BUSY;
        }
        if self.tx.len() < FIFO_DEPTH {
            sr |= SR_TFNF;
        }
        if self.tx.is_empty() {
            sr |= SR_TFE;
        }
        if !self.rx.is_empty() {
            sr |= SR_RFNE;
        }
        if self.rx.len() == FIFO_DEPTH {
            sr |= SR_RFF;
        }
        sr
    }

    /// The three output levels: `irq`, `tx-req`, `rx-req`.
    fn outputs(&self) -> [bool; 3] {
        [
            self.risr() & self.imr != 0,
            self.enabled && self.dmacr & DMACR_TDMAE != 0 && self.tx.len() as u32 <= self.dmatdlr,
            self.enabled && self.dmacr & DMACR_RDMAE != 0 && self.rx.len() as u32 > self.dmardlr,
        ]
    }

    /// Whether a transfer may start now.
    fn can_start(&self, layout: &Layout) -> bool {
        if !self.enabled || self.ser & 0xf == 0 || self.xfer.is_some() || self.frame.is_some() {
            return false;
        }
        let tmod = self.tmod(layout);
        if self.frf(layout) == 0 {
            return !self.tx.is_empty();
        }
        let needed = self.preamble_entries();
        match tmod {
            TMOD_RX | TMOD_EEPROM => self.tx.len() >= needed,
            _ => self.tx.len() >= needed.max(1),
        }
    }

    /// End the transfer, giving back the select it held.
    fn end(&mut self) -> Step {
        self.xfer = None;
        Step::End(self.held.take().map(ChipSelect))
    }

    /// Plan what happens next, a frame that starts doing so at `at` (this
    /// block's tick, or where the processor whose write started it stands).
    /// Lock held, nothing called outward.
    fn step(&mut self, layout: &Layout, at: u64) -> Step {
        if self.frame.is_some() {
            return Step::Idle;
        }
        let mut select = None;
        if self.xfer.is_none() {
            if !self.can_start(layout) {
                return Step::Idle;
            }
            let tmod = self.tmod(layout);
            let enhanced = self.frf(layout) != 0;
            if !enhanced && tmod == TMOD_RX {
                // The dummy word that started it.
                self.tx.pop_front();
            }
            self.xfer = Some(Xfer {
                tmod,
                receiving: tmod == TMOD_RX || (enhanced && tmod == TMOD_EEPROM),
                rx_left: (self.ctrlr1 & 0xffff) + 1,
                preamble: enhanced && (self.preamble_entries() != 0 || self.wait_cycles() != 0),
            });
            if self.held.is_none() {
                let cs = (self.ser & 0xf).trailing_zeros() as u8;
                self.held = Some(cs);
                select = Some(ChipSelect(cs));
            }
        }
        let Some(mut x) = self.xfer else {
            return Step::Idle;
        };
        let enhanced = self.frf(layout) != 0;
        let bits = self.frame_bits(layout);
        let data = self.data_lines(layout);
        let mut pieces = Pieces::default();
        let mut receive = false;
        if x.preamble {
            x.preamble = false;
            let trans_type = self.spi_ctrlr0 & 3;
            let inst_lines = if trans_type == 2 { data } else { Lines::SINGLE };
            let addr_lines = if trans_type >= 1 { data } else { Lines::SINGLE };
            let inst = self.inst_bits();
            if inst != 0 {
                let value = self.tx.pop_front().unwrap_or(0);
                pieces.push(Piece {
                    bits: inst,
                    value: value & mask(inst),
                    lines: inst_lines,
                });
            }
            let addr = self.addr_bits();
            if addr != 0 {
                let value = self.tx.pop_front().unwrap_or(0);
                pieces.push(Piece {
                    bits: addr.min(32),
                    value: value & mask(addr),
                    lines: addr_lines,
                });
            }
            let wait = self.wait_cycles();
            if wait != 0 {
                pieces.push(Piece {
                    bits: addr_lines.bits(u64::from(wait)) as u32,
                    value: 0,
                    lines: addr_lines,
                });
            }
        } else {
            if !x.receiving {
                match self.tx.pop_front() {
                    Some(word) => {
                        pieces.push(Piece {
                            bits,
                            value: word & mask(bits),
                            lines: data,
                        });
                        receive = x.tmod == TMOD_TR && !enhanced;
                    }
                    None if x.tmod == TMOD_EEPROM => x.receiving = true,
                    None => return self.end(),
                }
            }
            if x.receiving {
                if x.rx_left == 0 {
                    return self.end();
                }
                x.rx_left -= 1;
                pieces.push(Piece {
                    bits,
                    value: mask(bits),
                    lines: data,
                });
                receive = true;
            }
        }
        self.xfer = Some(x);
        self.seq = self.seq.wrapping_add(1);
        let clocks = pieces.clocks().max(1);
        self.frame = Some(Frame {
            done_at: at
                .max(self.tick)
                .saturating_add(clocks.saturating_mul(self.sckdv())),
            receive,
            rx: None,
            seq: self.seq,
        });
        Step::Begin {
            select,
            pieces,
            seq: self.seq,
        }
    }

    /// The frame in flight has ended.
    fn finish(&mut self, layout: &Layout) {
        let Some(frame) = self.frame.take() else {
            return;
        };
        if frame.receive {
            let word = frame.rx.unwrap_or(u32::MAX) & mask(self.frame_bits(layout));
            if self.rx.len() < FIFO_DEPTH {
                self.rx.push_back(word);
            } else {
                self.latched |= INT_RXO;
            }
        }
    }

    /// Disable: both FIFOs emptied, the transfer abandoned, the latched
    /// interrupts cleared. Returns the select to release.
    fn disable(&mut self) -> Option<ChipSelect> {
        self.enabled = false;
        self.tx.clear();
        self.rx.clear();
        self.xfer = None;
        self.frame = None;
        self.latched = 0;
        self.held.take().map(ChipSelect)
    }

    fn read(&mut self, layout: &Layout, offset: u64, debug: bool) -> u32 {
        match offset {
            CTRLR0 => self.ctrlr0,
            CTRLR1 => self.ctrlr1,
            SSIENR => u32::from(self.enabled),
            MWCR => self.mwcr,
            SER => self.ser,
            BAUDR => self.baudr,
            TXFTLR => self.txftlr,
            RXFTLR => self.rxftlr,
            TXFLR => self.tx.len() as u32,
            RXFLR => self.rx.len() as u32,
            SR => self.sr(),
            IMR => self.imr,
            ISR => self.risr() & self.imr,
            RISR => self.risr(),
            TXOICR | RXOICR | RXUICR | MSTICR | ICR => {
                let bits = match offset {
                    TXOICR => INT_TXO,
                    RXOICR => INT_RXO,
                    RXUICR => INT_RXU,
                    MSTICR => INT_MST,
                    _ => INT_TXO | INT_RXO | INT_RXU | INT_MST,
                };
                let was = self.latched & bits;
                if !debug {
                    self.latched &= !bits;
                }
                u32::from(was != 0)
            }
            DMACR => self.dmacr,
            DMATDLR => self.dmatdlr,
            DMARDLR => self.dmardlr,
            IDR => IDR_VALUE,
            VERSION => layout.version,
            DR0..=DR_LAST => {
                if debug {
                    self.rx.front().copied().unwrap_or(0)
                } else if let Some(word) = self.rx.pop_front() {
                    word
                } else {
                    self.latched |= INT_RXU;
                    0
                }
            }
            // The XIP receive-overflow clear: nothing overflows here.
            XRXOICR => 0,
            RX_SAMPLE_DELAY => self.rx_sample_delay,
            SPI_CTRLR0 => self.spi_ctrlr0,
            ENDIAN => self.endian,
            _ => XIP_REGS
                .iter()
                .position(|r| *r == offset)
                .map_or(0, |i| self.xip[i]),
        }
    }

    /// A register write. Returns a select to release, when one ends.
    fn write(&mut self, offset: u64, value: u32) -> Option<ChipSelect> {
        let disabled = !self.enabled;
        match offset {
            CTRLR0 if disabled => self.ctrlr0 = value,
            CTRLR1 if disabled => self.ctrlr1 = value & 0xffff,
            SSIENR => {
                if value & 1 == 0 {
                    return self.disable();
                }
                self.enabled = true;
            }
            MWCR => self.mwcr = value & 0x7,
            SER => {
                self.ser = value & 0xf;
                if self.ser == 0 && self.xfer.is_none() && self.frame.is_none() {
                    return self.held.take().map(ChipSelect);
                }
            }
            BAUDR if disabled => self.baudr = value & 0xffff,
            TXFTLR => self.txftlr = value & 0x1f,
            RXFTLR => self.rxftlr = value & 0x1f,
            IMR => self.imr = value & INT_ALL,
            DMACR => self.dmacr = value & (DMACR_RDMAE | DMACR_TDMAE),
            DMATDLR => self.dmatdlr = value & 0x1f,
            DMARDLR => self.dmardlr = value & 0x1f,
            DR0..=DR_LAST => {
                // A disabled block holds its FIFOs empty.
                if self.enabled {
                    if self.tx.len() < FIFO_DEPTH {
                        self.tx.push_back(value);
                    } else {
                        self.latched |= INT_TXO;
                    }
                }
            }
            RX_SAMPLE_DELAY if disabled => self.rx_sample_delay = value & 0xff,
            SPI_CTRLR0 if disabled => self.spi_ctrlr0 = value,
            ENDIAN => self.endian = value,
            _ => {
                if let Some(i) = XIP_REGS.iter().position(|r| *r == offset) {
                    self.xip[i] = value;
                }
            }
        }
        None
    }
}

/// The three outputs, connected at realize time.
#[derive(Debug, Default)]
struct Outputs {
    irq: Option<WireSource>,
    tx_req: Option<WireSource>,
    rx_req: Option<WireSource>,
}

struct Shared {
    layout: Layout,
    state: Mutex<State>,
    bus: Arc<SpiBus>,
    outputs: Mutex<Outputs>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// The `xip` input's level. Not state: a load is followed by every net
    /// announcing itself again.
    xip: AtomicBool,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("layout", &self.layout);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish_non_exhaustive()
    }
}

/// Clock one phase through the selected slave, in the slave's own words when
/// the phase is a whole number of them. **No lock held.**
fn clock(bus: &SpiBus, piece: Piece) -> u32 {
    let word = bus
        .selected()
        .and_then(|cs| bus.slave(cs))
        .map_or(8, |s| u32::from(s.format().bits))
        .max(1);
    // A dummy phase longer than a word is always split, rounding up.
    let split = piece.bits > word && (piece.bits.is_multiple_of(word) || piece.bits > 32);
    if !split {
        return bus.transfer_wide(piece.value, piece.lines) & mask(piece.bits);
    }
    let chunks = piece.bits.div_ceil(word);
    let mut acc: u32 = 0;
    for i in (0..chunks).rev() {
        let shift = i * word;
        let out = if shift < 32 {
            (piece.value >> shift) & mask(word)
        } else {
            0
        };
        let back = bus.transfer_wide(out, piece.lines) & mask(word);
        acc = if word >= 32 {
            back
        } else {
            (acc << word) | back
        };
    }
    acc & mask(piece.bits)
}

impl Shared {
    fn new(layout: Layout, bus: Arc<SpiBus>) -> Shared {
        Shared {
            layout,
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on(&layout)),
            bus,
            outputs: Mutex::with_rank(LockRank::WIRE, Outputs::default()),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: LazyLink::new(),
            xip: AtomicBool::new(false),
        }
    }

    /// One AHB read through the XIP window: a whole transfer of its own on
    /// the bus, as `xip_ctrl` describes it, for the `dst.len()` bytes at
    /// serial-memory address `offset`. **No lock held** across the bus.
    fn xip_read(&self, offset: u64, dst: &mut [u8]) -> MemResult {
        let (ctrl, inst, mode, ser) = {
            let state = self.state.lock();
            if state.xfer.is_some() || state.frame.is_some() || state.held.is_some() {
                // The bus is in the middle of a transfer of the register
                // interface's; nothing says the block interleaves the two.
                return Err(BusError::BadAccess);
            }
            (
                state.xip[XIP_CTRL_AT],
                state.xip[XIP_INCR_AT],
                state.xip[XIP_MODE_AT],
                state.xip[XIP_SER_AT],
            )
        };
        if ser & 0xf == 0 || self.bus.selected().is_some() {
            return Err(BusError::BadAccess);
        }
        let data = Lines(1 << (ctrl & 3));
        let trans_type = (ctrl >> 2) & 3;
        let inst_lines = if trans_type == 2 { data } else { Lines::SINGLE };
        let addr_lines = if trans_type >= 1 { data } else { Lines::SINGLE };
        let addr_bits = ((ctrl >> 4) & 0xf) * 4;
        let inst_bits = [0, 4, 8, 16][((ctrl >> 9) & 3) as usize];
        let wait = (ctrl >> 13) & 0x1f;
        let mode_bits = [2, 4, 8, 16][((ctrl >> 26) & 3) as usize];
        let mut phases: Vec<Piece> = Vec::with_capacity(4 + dst.len());
        if ctrl & XIP_INST_EN != 0 && inst_bits != 0 {
            phases.push(Piece {
                bits: inst_bits,
                value: inst & mask(inst_bits),
                lines: inst_lines,
            });
        }
        if addr_bits != 0 {
            phases.push(Piece {
                bits: addr_bits.min(32),
                value: (offset as u32) & mask(addr_bits),
                lines: addr_lines,
            });
        }
        if ctrl & XIP_MD_BITS_EN != 0 {
            phases.push(Piece {
                bits: mode_bits,
                value: mode & mask(mode_bits),
                lines: addr_lines,
            });
        }
        if wait != 0 {
            phases.push(Piece {
                bits: addr_lines.bits(u64::from(wait)) as u32,
                value: 0,
                lines: addr_lines,
            });
        }
        let cs = ChipSelect((ser & 0xf).trailing_zeros() as u8);
        self.bus.select(Some(cs));
        for piece in phases {
            clock(&self.bus, piece);
        }
        // The data frame is the access's own size, at most 32 bits, and a
        // frame's first bit on the wire is its most significant: a word
        // read gives the four bytes at the address most significant first.
        for frame in dst.chunks_mut(4) {
            for byte in frame.iter_mut().rev() {
                *byte = clock(
                    &self.bus,
                    Piece {
                        bits: 8,
                        value: 0xff,
                        lines: data,
                    },
                ) as u8;
            }
        }
        self.bus.select(None);
        Ok(())
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NEVER => None,
            at => Some(at),
        }
    }

    /// Republish what the lock-free lazy surface reads.
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let next = state.frame.map_or(NEVER, |f| {
            if f.done_at > state.tick {
                f.done_at
            } else {
                NEVER
            }
        });
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Drive the three outputs. **No lock held.**
    fn refresh_outputs(&self) {
        let levels = self.state.lock().outputs();
        let pins = {
            let o = self.outputs.lock();
            [o.irq.clone(), o.tx_req.clone(), o.rx_req.clone()]
        };
        for (pin, level) in pins.into_iter().zip(levels) {
            if let Some(pin) = pin {
                pin.set(Level::from_bool(level));
            }
        }
    }

    fn release(&self, cs: Option<ChipSelect>) {
        if let Some(cs) = cs
            && self.bus.selected() == Some(cs)
        {
            self.bus.select(None);
        }
    }

    /// Start whatever can start at the tick the state stands at — or, for a
    /// register write, where its writer stands (`writer`), if that is
    /// further. **No lock held**: the exchange with the slave is an outward
    /// call.
    fn pump(&self, writer: Option<u64>) {
        loop {
            let step = {
                let mut state = self.state.lock();
                let at = writer.unwrap_or(state.tick);
                state.step(&self.layout, at)
            };
            match step {
                Step::Idle => break,
                Step::End(cs) => self.release(cs),
                Step::Begin {
                    select,
                    pieces,
                    seq,
                } => {
                    if let Some(cs) = select {
                        self.bus.select(Some(cs));
                    }
                    let mut word = u32::MAX;
                    for piece in pieces.items.into_iter().flatten() {
                        word = clock(&self.bus, piece);
                    }
                    let mut state = self.state.lock();
                    if let Some(frame) = &mut state.frame
                        && frame.seq == seq
                    {
                        frame.rx = Some(word);
                    }
                }
            }
        }
        self.republish(&self.state.lock());
    }

    fn advance_to(&self, target: u64) {
        {
            let mut state = self.state.lock();
            if state.frame.is_none() {
                // Idle: nothing ends and every output is a function of
                // registers that did not move — every round of a board
                // that does not use the block. Only the cursor moves.
                state.tick = state.tick.max(target);
                self.tick.store(state.tick, Ordering::Relaxed);
                return;
            }
        }
        loop {
            let due = {
                let mut state = self.state.lock();
                match state.frame {
                    Some(frame) if frame.done_at <= target => {
                        state.tick = state.tick.max(frame.done_at);
                        state.finish(&self.layout);
                        true
                    }
                    _ => {
                        state.tick = state.tick.max(target);
                        false
                    }
                }
            };
            if !due {
                break;
            }
            self.pump(None);
        }
        self.republish(&self.state.lock());
        self.refresh_outputs();
    }

    fn reset_registers(&self) {
        let held = {
            let mut state = self.state.lock();
            let held = state.held.map(ChipSelect);
            *state = State {
                tick: state.tick,
                seq: state.seq,
                ..State::power_on(&self.layout)
            };
            self.republish(&state);
            held
        };
        self.release(held);
        self.refresh_outputs();
    }
}

/// The register block on the bus.
#[derive(Debug)]
struct Regs(Arc<Shared>);

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let lane = (offset & 3) as usize;
        if !matches!(dst.len(), 1 | 2 | 4) || lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let shared = &self.0;
        let reg = offset & !3;
        let value = if attrs.debug {
            shared.state.lock().read(&shared.layout, reg, true)
        } else {
            shared.lazy.sync(shared.tick.load(Ordering::Relaxed));
            let value = shared.state.lock().read(&shared.layout, reg, false);
            shared.refresh_outputs();
            shared.lazy.settle(shared.next_event_tick());
            value
        };
        dst.copy_from_slice(&value.to_le_bytes()[lane..lane + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let Ok(bytes) = <[u8; 4]>::try_from(src) else {
            return Err(BusError::BadAccess);
        };
        if offset & 3 != 0 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // Nearly every register here starts, feeds or ends a transfer;
            // a debugger's write is refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        let shared = &self.0;
        shared.lazy.sync(shared.tick.load(Ordering::Relaxed));
        // A transfer this write starts is timed from where the writer
        // stands, which on a board whose harts share a crystal may be ahead
        // of where this block was caught up to: that is what lets the frame's
        // end stop the writer's round (`LazyHandle::writer_tick`).
        let writer = shared
            .lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0));
        let release = shared.state.lock().write(offset, u32::from_le_bytes(bytes));
        shared.release(release);
        shared.pump(writer);
        shared.refresh_outputs();
        shared.lazy.settle(shared.next_event_tick());
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The whole window: the registers at its foot, and every byte of it the
/// serial memory while XIP is enabled.
#[derive(Debug)]
struct Window(Regs);

impl MemOps for Window {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let shared = &(self.0).0;
        if shared.xip.load(Ordering::Relaxed) {
            if attrs.debug {
                // A read here is a transfer the flash takes part in; a
                // debugger's is refused rather than let it change the flash.
                return Err(BusError::BadAccess);
            }
            return shared.xip_read(offset, dst);
        }
        if offset >= REGION_BYTES {
            return Err(BusError::Unassigned);
        }
        self.0.read(offset, dst, attrs)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        // The XIP path reads only; writes reach the registers either way.
        if offset >= REGION_BYTES {
            return Err(BusError::Unassigned);
        }
        self.0.write(offset, src, attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The `xip` input.
#[derive(Debug)]
struct XipPin {
    shared: Arc<Shared>,
    drivers: FanIn,
}

impl WireSink for XipPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.drivers.set(src, level);
        let high = self.drivers.resolve(Resolve::Or).is_high();
        self.shared.xip.store(high, Ordering::Relaxed);
    }
}

/// One K210 SPI master.
#[derive(Debug)]
pub struct Spi {
    shared: Arc<Shared>,
    region: RegionRef,
    window: RegionRef,
    index: u32,
    /// The input pins handed out, kept alive here: a net holds its sinks
    /// weakly.
    pins: Mutex<Vec<Arc<XipPin>>>,
}

impl Spi {
    /// Validate `props` and build the device.
    ///
    /// * `index` — 0, 1 or 3: which SPI this is, and so which `ctrlr0`
    ///   layout it has. Required.
    /// * `bus` — the named SPI bus it masters (default `spi<index>`).
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or missing property or an index
    /// that is not a K210 SPI master.
    pub fn new(props: &Props) -> Result<Spi> {
        let mut r = props.reader();
        let index = r.require::<u64>("index")?;
        if !matches!(index, 0 | 1 | 3) {
            return Err(Error::Property(format!(
                "`index` is {index}; the K210's SPI masters are 0, 1 and 3 (SPI2 is the slave)"
            )));
        }
        let bus_name = r.or("bus", format!("spi{index}"))?;
        r.finish()?;
        Ok(Spi::with_bus(
            buses::attach(props, &bus_name)?,
            index as u32,
        ))
    }

    /// SPI `index` mastering a bus the caller already holds.
    ///
    /// # Panics
    ///
    /// Never; an index other than 3 gets the SPI0/SPI1 layout.
    #[must_use]
    pub fn with_bus(bus: Arc<SpiBus>, index: u32) -> Spi {
        let layout = if index == 3 { LAYOUT_DWC } else { LAYOUT_APB };
        let shared = Arc::new(Shared::new(layout, bus));
        let region = Arc::new(Region::io(
            "spi",
            REGION_BYTES,
            Arc::new(Regs(Arc::clone(&shared))),
        ));
        let window = Arc::new(Region::io(
            "spi-window",
            WINDOW_BYTES,
            Arc::new(Window(Regs(Arc::clone(&shared)))),
        ));
        Spi {
            shared,
            region,
            window,
            index,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// The bus this controller masters.
    #[must_use]
    pub fn bus(&self) -> &Arc<SpiBus> {
        &self.shared.bus
    }

    /// Which SPI this is.
    #[must_use]
    pub fn index(&self) -> u32 {
        self.index
    }
}

impl Device for Spi {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_registers();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        for v in [
            s.ctrlr0,
            s.ctrlr1,
            u32::from(s.enabled),
            s.mwcr,
            s.ser,
            s.baudr,
            s.txftlr,
            s.rxftlr,
            s.imr,
            s.latched,
            s.dmacr,
            s.dmatdlr,
            s.dmardlr,
            s.rx_sample_delay,
            s.spi_ctrlr0,
            s.endian,
        ] {
            w.write_u32(v)?;
        }
        for v in s.xip {
            w.write_u32(v)?;
        }
        for fifo in [&s.tx, &s.rx] {
            w.write_u32(fifo.len() as u32)?;
            for v in fifo {
                w.write_u32(*v)?;
            }
        }
        w.write_bool(s.xfer.is_some())?;
        if let Some(x) = s.xfer {
            w.write_u32(x.tmod)?;
            w.write_bool(x.receiving)?;
            w.write_u32(x.rx_left)?;
            w.write_bool(x.preamble)?;
        }
        w.write_bool(s.frame.is_some())?;
        if let Some(f) = s.frame {
            w.write_u64(f.done_at)?;
            w.write_bool(f.receive)?;
            w.write_bool(f.rx.is_some())?;
            w.write_u32(f.rx.unwrap_or(0))?;
            w.write_u64(f.seq)?;
        }
        w.write_u8(s.held.unwrap_or(0xff))?;
        w.write_u64(s.tick)?;
        w.write_u64(s.seq)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::power_on(&self.shared.layout);
        s.ctrlr0 = r.read_u32()?;
        s.ctrlr1 = r.read_u32()? & 0xffff;
        s.enabled = r.read_u32()? & 1 != 0;
        s.mwcr = r.read_u32()? & 0x7;
        s.ser = r.read_u32()? & 0xf;
        s.baudr = r.read_u32()? & 0xffff;
        s.txftlr = r.read_u32()? & 0x1f;
        s.rxftlr = r.read_u32()? & 0x1f;
        s.imr = r.read_u32()? & INT_ALL;
        s.latched = r.read_u32()? & (INT_TXO | INT_RXU | INT_RXO | INT_MST);
        s.dmacr = r.read_u32()? & (DMACR_RDMAE | DMACR_TDMAE);
        s.dmatdlr = r.read_u32()? & 0x1f;
        s.dmardlr = r.read_u32()? & 0x1f;
        s.rx_sample_delay = r.read_u32()? & 0xff;
        s.spi_ctrlr0 = r.read_u32()?;
        s.endian = r.read_u32()?;
        for v in &mut s.xip {
            *v = r.read_u32()?;
        }
        for fifo in [&mut s.tx, &mut s.rx] {
            let len = r.read_u32()? as usize;
            if len > FIFO_DEPTH {
                return Err(Error::State(format!(
                    "a K210 SPI FIFO of {len} entries; it holds {FIFO_DEPTH}"
                )));
            }
            for _ in 0..len {
                fifo.push_back(r.read_u32()?);
            }
        }
        if r.read_bool()? {
            s.xfer = Some(Xfer {
                tmod: r.read_u32()? & 3,
                receiving: r.read_bool()?,
                rx_left: r.read_u32()?,
                preamble: r.read_bool()?,
            });
        }
        if r.read_bool()? {
            let done_at = r.read_u64()?;
            let receive = r.read_bool()?;
            let has = r.read_bool()?;
            let word = r.read_u32()?;
            s.frame = Some(Frame {
                done_at,
                receive,
                rx: has.then_some(word),
                seq: r.read_u64()?,
            });
        }
        s.held = match r.read_u8()? {
            0xff => None,
            cs if cs < 4 => Some(cs),
            cs => {
                return Err(Error::State(format!(
                    "a K210 SPI holding chip select {cs}; it has four"
                )));
            }
        };
        s.tick = r.read_u64()?;
        s.seq = r.read_u64()?;
        let held = s.held;
        {
            let mut state = self.shared.state.lock();
            *state = s;
            self.shared.republish(&state);
        }
        // A held select is re-established without telling the slave: it
        // was never released (`SpiBus::restore_select`).
        if let Some(cs) = held {
            self.shared.bus.restore_select(Some(ChipSelect(cs)));
        }
        self.shared.refresh_outputs();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.region)),
            "window" => Some(Arc::clone(&self.window)),
            _ => None,
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port != XIP_PIN {
            return None;
        }
        let pin = Arc::new(XipPin {
            shared: Arc::clone(&self.shared),
            drivers: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        {
            let mut outputs = self.shared.outputs.lock();
            match port {
                IRQ_PIN => outputs.irq = Some(source),
                TX_REQ_PIN => outputs.tx_req = Some(source),
                RX_REQ_PIN => outputs.rx_req = Some(source),
                _ => {
                    return Err(Error::Config {
                        at: port.to_string(),
                        message: format!(
                            "a K210 SPI drives `{IRQ_PIN}`, `{TX_REQ_PIN}` and `{RX_REQ_PIN}`"
                        ),
                    });
                }
            }
        }
        self.shared.refresh_outputs();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if matches!(port, IRQ_PIN | TX_REQ_PIN | RX_REQ_PIN) {
            self.shared.refresh_outputs();
        }
    }

    fn is_lazy(&self) -> bool {
        // A frame ends at a tick, and firmware polling `sr` must see it.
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
        // So that a write can be placed where its writer stands, and a frame
        // it starts ends that writer's round on its last clock.
        handle.read_at_readers();
        self.shared.lazy.attach(handle);
    }
}

impl Instance for Spi {}

/// The `k210.spi` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Kendryte K210 SPI0/SPI1/SPI3: a DW_apb_ssi master on a named SPI bus, standard \
              and dual/quad/octal enhanced frames, timed on the block clock, interrupt and DMA \
              requests",
    properties: &[
        PropertySpec {
            name: "index",
            kind: ValueKind::Uint,
            required: true,
            summary: "which SPI: 0, 1 or 3 (decides the ctrlr0 field layout)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named SPI bus it masters (default `spi<index>`)",
        },
    ],
    construct: |props| Ok(Box::new(Spi::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Spi::new(props)?)))
}

/// What the validator should know about `k210.spi`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(
                PropSchema::new("index", ValueKind::Uint)
                    .required()
                    .range(0, 3),
            )
            .prop(PropSchema::new("bus", ValueKind::Str))
            .region("")
            .region("regs")
            .region("window")
            .port(IRQ_PIN, PortDir::Out)
            .port(TX_REQ_PIN, PortDir::Out)
            .port(RX_REQ_PIN, PortDir::Out)
            .port(XIP_PIN, PortDir::In),
    ]
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::bus::spi::{BitOrder, Format, Mode, SpiSlave};
    use crate::core::sync::AtomicBool;
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

    pub(crate) const TMOD_TX: u32 = 1;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub(crate) enum Event {
        Select(bool),
        /// A word, the lines it came on, and the `D/CX` level it met.
        Word(u32, u8, bool),
    }

    /// A slave that logs what reaches it and answers from a counter.
    #[derive(Debug)]
    pub(crate) struct Rec {
        bits: u8,
        log: Mutex<Vec<Event>>,
        next: Mutex<u32>,
        /// A `D/CX` pin, moved by the test as a GPIOHS write would.
        pub(crate) dc: AtomicBool,
    }

    impl Rec {
        pub(crate) fn new(bits: u8) -> Arc<Rec> {
            Arc::new(Rec {
                bits,
                log: Mutex::with_rank(LockRank::LEAF, Vec::new()),
                next: Mutex::with_rank(LockRank::LEAF, 0x40),
                dc: AtomicBool::new(false),
            })
        }

        pub(crate) fn take(&self) -> Vec<Event> {
            core::mem::take(&mut *self.log.lock())
        }

        pub(crate) fn words(&self) -> Vec<u32> {
            self.take()
                .into_iter()
                .filter_map(|e| match e {
                    Event::Word(w, ..) => Some(w),
                    Event::Select(_) => None,
                })
                .collect()
        }
    }

    impl SpiSlave for Rec {
        fn format(&self) -> Format {
            Format::new(Mode::Mode0, self.bits, BitOrder::MsbFirst)
        }
        fn select(&self, selected: bool) {
            self.log.lock().push(Event::Select(selected));
        }
        fn transfer(&self, mosi: u32) -> u32 {
            self.transfer_wide(mosi, Lines::SINGLE)
        }
        fn transfer_wide(&self, mosi: u32, lines: Lines) -> u32 {
            let dc = self.dc.load(Ordering::Relaxed);
            self.log.lock().push(Event::Word(mosi, lines.0, dc));
            let mut next = self.next.lock();
            let out = *next;
            *next += 1;
            out
        }
    }

    #[derive(Debug, Default)]
    pub(crate) struct Probe(AtomicBool);

    impl Probe {
        pub(crate) fn high(&self) -> bool {
            self.0.load(Ordering::Relaxed)
        }
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.0.store(level.is_high(), Ordering::Relaxed);
        }
    }

    pub(crate) fn watch(dev: &dyn Device, port: &str) -> (Arc<Wire>, Arc<Probe>) {
        let id = WireIdAllocator::new().alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(port, WireSource::new(Arc::clone(&wire), id))
            .unwrap();
        (wire, probe)
    }

    pub(crate) fn rig(index: u32, bits: u8) -> (Spi, Arc<Rec>) {
        let bus = Arc::new(SpiBus::new());
        let rec = Rec::new(bits);
        bus.attach(ChipSelect(0), Arc::clone(&rec) as Arc<dyn SpiSlave>)
            .unwrap();
        (Spi::with_bus(bus, index), rec)
    }

    pub(crate) fn rd(dev: &Spi, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        Regs(Arc::clone(&dev.shared))
            .read(offset, &mut b, MemAttrs::DEFAULT)
            .unwrap();
        u32::from_le_bytes(b)
    }

    fn peek(dev: &Spi, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        Regs(Arc::clone(&dev.shared))
            .read(offset, &mut b, MemAttrs::DEBUG)
            .unwrap();
        u32::from_le_bytes(b)
    }

    pub(crate) fn wr(dev: &Spi, offset: u64, value: u32) {
        Regs(Arc::clone(&dev.shared))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    pub(crate) fn tick(dev: &Spi, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `spi_init` then `spi_set_tmod`, for either layout: `bits`-bit frames
    /// in `frf`, `SCKDV` = `baud`.
    pub(crate) fn init(dev: &Spi, frf: u32, bits: u32, tmod: u32, baud: u32) {
        let l = dev.shared.layout;
        wr(dev, SSIENR, 0);
        wr(dev, BAUDR, baud);
        wr(dev, IMR, 0);
        wr(dev, DMACR, 0);
        wr(dev, DMATDLR, 0x10);
        wr(dev, DMARDLR, 0);
        wr(dev, SER, 0);
        wr(
            dev,
            CTRLR0,
            (frf << l.frf_shift) | ((bits - 1) << l.dfs_shift) | (tmod << l.tmod_shift),
        );
        wr(dev, SPI_CTRLR0, 0);
    }

    fn sr(dev: &Spi) -> u32 {
        rd(dev, SR)
    }

    #[test]
    fn an_xip_read_is_one_transfer_as_xip_ctrl_describes_it() {
        let (dev, rec) = rig(3, 8);
        let window = Window(Regs(Arc::clone(&dev.shared)));
        // Kboot's setting: quad, instruction on one line and the address on
        // four (TRANS_TYPE 1), an 8-bit instruction, a 24-bit address, an
        // 8-bit mode field and four wait cycles.
        let ctrl = (2 << 26) | (1 << 22) | (4 << 13) | (1 << 12) | (2 << 9) | (6 << 4) | (1 << 2) | 2;
        wr(&dev, XIP_CTRL, ctrl);
        wr(&dev, XIP_INCR_INST, 0xeb);
        wr(&dev, XIP_MODE_BITS, 0xa5);
        wr(&dev, XIP_SER, 1);
        let mut word = [0u8; 4];
        // XIP off: the foot of the window is the registers, the rest nothing.
        window.read(XIP_CTRL, &mut word, MemAttrs::DEFAULT).unwrap();
        assert_eq!(u32::from_le_bytes(word), ctrl);
        assert_eq!(
            window.read(0x1005, &mut word, MemAttrs::DEFAULT),
            Err(BusError::Unassigned)
        );
        assert!(rec.take().is_empty());
        dev.shared.xip.store(true, Ordering::Relaxed);
        assert_eq!(
            window.read(0x12_3456, &mut word, MemAttrs::DEBUG),
            Err(BusError::BadAccess),
            "a debugger's read would clock the flash"
        );
        assert!(rec.take().is_empty());
        window.read(0x12_3456, &mut word, MemAttrs::DEFAULT).unwrap();
        // The counter slave answered 0x40, 0x41, ... and the data were the
        // last four of its answers, one 32-bit frame.
        let q = Lines::QUAD.0;
        assert_eq!(
            rec.take(),
            [
                Event::Select(true),
                Event::Word(0xeb, 1, false),
                Event::Word(0x12, q, false),
                Event::Word(0x34, q, false),
                Event::Word(0x56, q, false),
                Event::Word(0xa5, q, false),
                Event::Word(0, q, false),
                Event::Word(0, q, false),
                Event::Word(0xff, q, false),
                Event::Word(0xff, q, false),
                Event::Word(0xff, q, false),
                Event::Word(0xff, q, false),
                Event::Select(false),
            ]
        );
        assert_eq!(u32::from_le_bytes(word), 0x4748_494a, "first byte most significant");
        // Writes still reach the registers.
        window
            .write(BAUDR, &4u32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(peek(&dev, BAUDR), 4);
    }

    #[test]
    fn reset_values_in_both_layouts() {
        for (index, ctrlr0, version) in [
            (0, 0x0007_0000, 0x3332_302a),
            (1, 0x0007_0000, 0x3332_302a),
            (3, 0x0000_0007, 0x3130_312a),
        ] {
            let (dev, _) = rig(index, 8);
            assert_eq!(rd(&dev, CTRLR0), ctrlr0);
            assert_eq!(rd(&dev, VERSION), version);
            assert_eq!(rd(&dev, IDR), IDR_VALUE);
            assert_eq!(rd(&dev, SR), SR_TFNF | SR_TFE);
            assert_eq!(rd(&dev, IMR), 0x3f);
            for reg in [
                CTRLR1,
                SSIENR,
                MWCR,
                SER,
                BAUDR,
                TXFTLR,
                RXFTLR,
                TXFLR,
                RXFLR,
                ISR,
                RISR,
                DMACR,
                DMATDLR,
                DMARDLR,
                RX_SAMPLE_DELAY,
                SPI_CTRLR0,
                XIP_CTRL,
                ENDIAN,
            ] {
                assert_eq!(rd(&dev, reg), 0, "{reg:#x}");
            }
        }
    }

    #[test]
    fn the_layout_follows_the_index() {
        // SPI3's TMOD is at 10, where SPI0's is at 8.
        let (dev, rec) = rig(3, 8);
        init(&dev, 0, 8, TMOD_TX, 2);
        assert_eq!(rd(&dev, CTRLR0), (1 << 10) | 7);
        wr(&dev, SSIENR, 1);
        wr(&dev, SER, 1);
        wr(&dev, DR0, 0x5a);
        tick(&dev, 100);
        assert_eq!(rec.words(), [0x5a]);
        assert_eq!(rd(&dev, RXFLR), 0, "transmit-only keeps no answer");
    }

    #[test]
    fn a_transmit_goes_out_in_order_and_takes_its_time() {
        let (dev, rec) = rig(0, 8);
        init(&dev, 0, 8, TMOD_TX, 4);
        wr(&dev, SSIENR, 1);
        wr(&dev, SER, 1);
        for b in [0x11, 0x22, 0x33] {
            wr(&dev, DR0, b);
        }
        // The first frame started on the push; eight bits of four clocks.
        assert_eq!(
            rec.take(),
            [Event::Select(true), Event::Word(0x11, 1, false)]
        );
        assert_eq!(sr(&dev) & SR_BUSY, SR_BUSY);
        assert_eq!(rd(&dev, TXFLR), 2);
        assert_eq!(Device::next_event_tick(&dev), Some(32));
        tick(&dev, 31);
        assert_eq!(rec.take(), []);
        tick(&dev, 1);
        assert_eq!(rec.take(), [Event::Word(0x22, 1, false)]);
        tick(&dev, 64);
        assert_eq!(
            rec.take(),
            [Event::Word(0x33, 1, false), Event::Select(false)]
        );
        // What `spi_send_data_normal` waits for.
        assert_eq!(sr(&dev) & 0x05, 0x04);
        assert_eq!(rd(&dev, RXFLR), 0);
    }

    #[test]
    fn transmit_and_receive_keeps_every_answer() {
        let (dev, rec) = rig(1, 8);
        init(&dev, 0, 8, TMOD_TR, 2);
        wr(&dev, SSIENR, 1);
        for b in [1, 2, 3] {
            wr(&dev, DR0, b);
        }
        assert_eq!(rec.take(), [], "no slave selected, nothing starts");
        wr(&dev, SER, 1);
        tick(&dev, 3 * 16);
        assert_eq!(rec.words(), [1, 2, 3]);
        assert_eq!(rd(&dev, RXFLR), 3);
        assert_eq!(
            [rd(&dev, DR0), rd(&dev, DR0 + 4), rd(&dev, DR_LAST)],
            [0x40, 0x41, 0x42],
            "any `dr` alias is the FIFO"
        );
    }

    #[test]
    fn an_eeprom_read_sends_the_command_then_receives_ndf_frames() {
        // `spi_receive_data_standard`: TMOD = EEPROM, NDF, then the command
        // pushed and `ser` written.
        let (dev, rec) = rig(3, 8);
        init(&dev, 0, 8, TMOD_EEPROM, 2);
        wr(&dev, CTRLR1, 4 - 1);
        wr(&dev, SSIENR, 1);
        for b in [0x03, 0x00, 0x10, 0x00] {
            wr(&dev, DR0, b);
        }
        wr(&dev, SER, 1);
        tick(&dev, 8 * 16);
        assert_eq!(
            rec.words(),
            [0x03, 0x00, 0x10, 0x00, 0xff, 0xff, 0xff, 0xff],
            "the receive frames hold MOSI high"
        );
        assert_eq!(rd(&dev, RXFLR), 4);
        let got: Vec<u32> = (0..4).map(|_| rd(&dev, DR0)).collect();
        assert_eq!(
            got,
            [0x44, 0x45, 0x46, 0x47],
            "only the receive phase is kept"
        );
        assert_eq!(sr(&dev) & SR_BUSY, 0);
    }

    #[test]
    fn receive_only_discards_its_dummy() {
        let (dev, rec) = rig(0, 8);
        init(&dev, 0, 8, TMOD_RX, 2);
        wr(&dev, CTRLR1, 1);
        wr(&dev, SSIENR, 1);
        wr(&dev, SER, 1);
        tick(&dev, 100);
        assert_eq!(
            rec.take(),
            [],
            "receive-only waits for a word in the TX FIFO"
        );
        wr(&dev, DR0, 0xffff_ffff);
        tick(&dev, 100);
        assert_eq!(rec.words(), [0xff, 0xff]);
        assert_eq!(rd(&dev, TXFLR), 0);
        assert_eq!(rd(&dev, RXFLR), 2);
    }

    #[test]
    fn a_wide_frame_reaches_a_byte_wide_slave_most_significant_first() {
        let (dev, rec) = rig(0, 8);
        init(&dev, 0, 32, TMOD_TR, 2);
        wr(&dev, SSIENR, 1);
        wr(&dev, SER, 1);
        wr(&dev, DR0, 0x1122_3344);
        tick(&dev, 64);
        assert_eq!(rec.words(), [0x11, 0x22, 0x33, 0x44]);
        assert_eq!(rd(&dev, DR0), 0x4041_4243);
    }

    #[test]
    #[cfg(feature = "dev-flash-spinor")]
    fn a_quad_read_of_a_spinor_lands_on_the_data() {
        use crate::dev::flash::spinor::SpiNor;

        // `spi_init(3, MODE_0, SPI_FF_QUAD, 8)`, then
        // `spi_init_non_standard(3, 8, 24, 8, SPI_AITM_STANDARD)` and
        // `spi_receive_data_multiple` with the command [0x6B, address].
        let bus = Arc::new(SpiBus::new());
        let nor = SpiNor::new(&Props::new().with("size", 1u64 << 20)).unwrap();
        let image: Vec<u8> = (0..64u32).map(|i| (i * 7 + 3) as u8).collect();
        nor.load_image(0x1000, &image).unwrap();
        bus.attach(ChipSelect(0), nor.slave()).unwrap();
        let dev = Spi::with_bus(bus, 3);
        init(&dev, 2, 8, TMOD_EEPROM, 2);
        wr(&dev, SPI_CTRLR0, (8 << 11) | (2 << 8) | ((24 / 4) << 2));
        wr(&dev, CTRLR1, 16 - 1);
        wr(&dev, SSIENR, 1);
        wr(&dev, DR0, 0x6b);
        wr(&dev, DR0, 0x1008);
        wr(&dev, SER, 1);
        // Instruction 8 + address 24 + wait 8 clocks, then 16 frames of two
        // clocks each on four lines; two ticks a clock.
        assert_eq!(Device::next_event_tick(&dev), Some(2 * 40));
        tick(&dev, 2 * 40 + 2 * 2 * 16);
        let got: Vec<u8> = (0..16).map(|_| rd(&dev, DR0) as u8).collect();
        assert_eq!(got, image[8..24]);
        assert_eq!(sr(&dev), SR_TFNF | SR_TFE);
        assert_eq!(
            dev.bus().selected(),
            None,
            "the frame ends with the transfer"
        );
    }

    #[test]
    fn an_octal_lcd_stream_meets_dc_between_the_right_bytes() {
        // SPI0 octal, 8-bit frames, no instruction: each frame a strobe.
        let (dev, rec) = rig(0, 8);
        init(&dev, 3, 8, TMOD_TX, 2);
        wr(&dev, SPI_CTRLR0, 2);
        wr(&dev, SSIENR, 1);
        wr(&dev, SER, 1);
        // The command byte with D/CX low; a GPIOHS write raises it once
        // `sr` says the command went; then the data.
        wr(&dev, DR0, 0x2c);
        while sr(&dev) & 0x05 != 0x04 {
            tick(&dev, 1);
        }
        rec.dc.store(true, Ordering::Relaxed);
        wr(&dev, DR0, 0xf8);
        wr(&dev, DR0, 0x00);
        // A level moved while the second data byte still waits in the FIFO
        // reaches that byte, as on the panel.
        rec.dc.store(false, Ordering::Relaxed);
        tick(&dev, 100);
        assert_eq!(
            rec.take(),
            [
                Event::Select(true),
                Event::Word(0x2c, 8, false),
                Event::Select(false),
                Event::Select(true),
                Event::Word(0xf8, 8, true),
                Event::Word(0x00, 8, false),
                Event::Select(false),
            ]
        );
    }

    #[test]
    fn maixpys_octal_shapes_reach_a_byte_wide_panel_as_n_bytes() {
        // MaixPy-v1's `st7789.c` octal path (Apache-2.0, Canaan Inc.): a
        // command is an 8-bit instruction phase; data bytes are an 8-bit
        // address phase and then 8-bit frames; pixels are a 16-bit address
        // phase and 16-bit frames, and 32-bit ones likewise. Whatever the
        // phase, N bytes written reach an 8-bit slave as N bytes, on eight
        // lines, most significant first.
        let (dev, rec) = rig(0, 8);
        let send = |frame: u32, spi_ctrlr0: u32, words: &[u32]| {
            init(&dev, 3, frame, TMOD_TX, 2);
            wr(&dev, SPI_CTRLR0, spi_ctrlr0);
            wr(&dev, SSIENR, 1);
            wr(&dev, SER, 1);
            for w in words {
                wr(&dev, DR0, *w);
            }
            tick(&dev, 1000);
        };
        // `INST_L` 8 (2 at bit 8), `TRANS_TYPE` 2.
        send(8, (2 << 8) | 2, &[0x2c]);
        // `ADDR_L` 8 bits (2 at bit 2).
        send(8, (2 << 2) | 2, &[0x00, 0x01, 0x3f]);
        // `ADDR_L` 16 bits (4), 16-bit frames.
        send(16, (4 << 2) | 2, &[0xf800, 0x07e0, 0x001f]);
        // `ADDR_L` 32 bits (8), 32-bit frames: two pixels a word.
        send(32, (8 << 2) | 2, &[0x1234_5678, 0x9abc_def0]);
        let words: Vec<(u32, u8)> = rec
            .take()
            .into_iter()
            .filter_map(|e| match e {
                Event::Word(w, lines, _) => Some((w, lines)),
                Event::Select(_) => None,
            })
            .collect();
        let bytes: Vec<u32> = words.iter().map(|w| w.0).collect();
        assert_eq!(
            bytes,
            [
                0x2c, 0x00, 0x01, 0x3f, 0xf8, 0x00, 0x07, 0xe0, 0x00, 0x1f, 0x12, 0x34, 0x56,
                0x78, 0x9a, 0xbc, 0xde, 0xf0
            ]
        );
        assert!(words.iter().all(|w| w.1 == 8), "every byte on eight lines");
    }

    #[test]
    fn interrupts_follow_the_fifos_and_clear_on_read() {
        let (dev, _rec) = rig(0, 8);
        let (_w, irq) = watch(&dev, IRQ_PIN);
        init(&dev, 0, 8, TMOD_TR, 2);
        wr(&dev, IMR, INT_ALL);
        assert!(!irq.high(), "a disabled block drives no interrupt");
        wr(&dev, SSIENR, 1);
        assert_eq!(rd(&dev, RISR), INT_TXE);
        assert!(irq.high());
        wr(&dev, IMR, INT_ALL & !INT_TXE);
        assert!(!irq.high());
        // No slave selected: the FIFO only fills.
        for n in 0..=FIFO_DEPTH as u32 {
            wr(&dev, DR0, n);
        }
        assert_eq!(rd(&dev, TXFLR), FIFO_DEPTH as u32);
        assert_eq!(sr(&dev) & SR_TFNF, 0);
        assert_eq!(rd(&dev, ISR), INT_TXO);
        assert!(irq.high());
        assert_eq!(peek(&dev, TXOICR), 1, "a debug read clears nothing");
        assert_eq!(rd(&dev, TXOICR), 1);
        assert_eq!(rd(&dev, TXOICR), 0);
        assert!(!irq.high());
        assert_eq!(rd(&dev, DR0), 0);
        assert_eq!(rd(&dev, RISR) & INT_RXU, INT_RXU);
        assert_eq!(rd(&dev, ICR), 1);
        assert_eq!(rd(&dev, RISR) & INT_RXU, 0);
        // Send them all: RXF once the RX FIFO is above `rxftlr`, RXO when a
        // frame finds it full.
        wr(&dev, RXFTLR, 3);
        wr(&dev, SER, 1);
        tick(&dev, 4 * 16);
        assert_eq!(rd(&dev, RISR) & INT_RXF, INT_RXF);
        tick(&dev, 64 * 16);
        assert_eq!(rd(&dev, RXFLR), FIFO_DEPTH as u32);
        assert_eq!(sr(&dev) & SR_RFF, SR_RFF);
        assert_eq!(rd(&dev, RISR) & INT_RXO, 0, "32 frames fit");
        wr(&dev, DR0, 0x99);
        tick(&dev, 16);
        assert_eq!(rd(&dev, RXOICR), 1);
    }

    #[test]
    fn the_dma_requests_are_levels() {
        let (dev, _rec) = rig(0, 8);
        let (_t, tx) = watch(&dev, TX_REQ_PIN);
        let (_r, rx) = watch(&dev, RX_REQ_PIN);
        init(&dev, 0, 8, TMOD_TR, 2);
        wr(&dev, DMATDLR, 2);
        wr(&dev, DMACR, DMACR_TDMAE | DMACR_RDMAE);
        assert!(!tx.high(), "disabled");
        wr(&dev, SSIENR, 1);
        assert!(tx.high() && !rx.high());
        for n in 0..3 {
            wr(&dev, DR0, n);
        }
        assert!(!tx.high(), "three is above the level of two");
        wr(&dev, SER, 1);
        // The first frame started at once; two are left in the FIFO.
        assert!(tx.high());
        tick(&dev, 16);
        assert!(rx.high());
        rd(&dev, DR0);
        assert!(!rx.high());
    }

    #[test]
    fn debug_reads_have_no_side_effects_and_debug_writes_are_refused() {
        let (dev, _rec) = rig(0, 8);
        init(&dev, 0, 8, TMOD_TR, 2);
        wr(&dev, SSIENR, 1);
        wr(&dev, SER, 1);
        wr(&dev, DR0, 0x12);
        tick(&dev, 16);
        assert_eq!(peek(&dev, DR0), 0x40);
        assert_eq!(peek(&dev, DR0), 0x40);
        assert_eq!(rd(&dev, RXFLR), 1, "a debugger popped nothing");
        assert_eq!(peek(&dev, RXUICR), 0);
        assert_eq!(
            Regs(Arc::clone(&dev.shared)).write(DR0, &[0; 4], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(rd(&dev, TXFLR), 0);
    }

    #[test]
    fn the_control_registers_hold_while_enabled_and_disabling_empties() {
        let (dev, rec) = rig(0, 8);
        init(&dev, 0, 8, TMOD_TX, 2);
        wr(&dev, SSIENR, 1);
        wr(&dev, CTRLR0, 0);
        wr(&dev, BAUDR, 100);
        assert_eq!(rd(&dev, CTRLR0), (7 << 16) | (TMOD_TX << 8));
        assert_eq!(rd(&dev, BAUDR), 2);
        wr(&dev, SER, 1);
        for n in 0..4 {
            wr(&dev, DR0, n);
        }
        assert_eq!(dev.bus().selected(), Some(ChipSelect(0)));
        wr(&dev, SSIENR, 0);
        assert_eq!(dev.bus().selected(), None);
        assert_eq!(rd(&dev, TXFLR), 0);
        assert_eq!(sr(&dev), SR_TFNF | SR_TFE);
        assert_eq!(Device::next_event_tick(&dev), None);
        assert_eq!(rec.words(), [0]);
    }

    #[test]
    fn a_snapshot_round_trips_mid_transfer() {
        let (saved, _) = rig(3, 8);
        init(&saved, 0, 8, TMOD_EEPROM, 6);
        wr(&saved, CTRLR1, 7);
        wr(&saved, IMR, INT_RXF);
        wr(&saved, SSIENR, 1);
        for b in [0x03, 0, 0, 0] {
            wr(&saved, DR0, b);
        }
        wr(&saved, SER, 1);
        tick(&saved, 6 * 8 * 5 + 7);
        let (restored, rec) = rig(3, 8);
        super::super::round_trip(&saved, &restored);
        let before = saved.shared.state.lock().clone();
        let after = restored.shared.state.lock().clone();
        assert_eq!(before, after, "identical state");
        assert_eq!(restored.bus().selected(), Some(ChipSelect(0)));
        assert_eq!(rec.take(), [], "a restored select is not an edge");
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        for dev in [&saved, &restored] {
            tick(dev, 6 * 8 * 8);
            assert_eq!(rd(dev, RXFLR), 8);
            assert_eq!(sr(dev) & SR_BUSY, 0);
        }
        Device::reset(&restored, ResetKind::Cold);
        assert_eq!(rd(&restored, CTRLR0), 7);
        assert_eq!(rd(&restored, RXFLR), 0);
    }
}
