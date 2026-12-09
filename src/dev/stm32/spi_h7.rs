//! The STM32H7 SPI: the third SPI IP ST shipped, with its FIFOs, its transfer
//! counter and its split data registers.
//!
//! One class, `stm32.spi-h7`. `stm32.spi` (`spi.rs`) explains why this is a
//! second module rather than a third `variant` of `stm32.spi`: nothing in that
//! block's `0x00`–`0x20` register map survives. The configuration moved into
//! `CFG1`/`CFG2`, `CR2` became a transfer counter, `DR` split into `TXDR` and
//! `RXDR`, the flags became packet flags, and a frame runs to 32 bits.
//!
//! # Sources
//!
//! ST **RM0433** Rev 9 (STM32H742/743/753/750), chapter **50** *Serial
//! peripheral interface (SPI)*: §50.3 Table 422 for the per-instance FIFO and
//! frame sizes, §50.4.10–§50.4.14 for the start, transfer, disable, packing
//! and DMA procedures, §50.5.2 for the error flags and §50.11 for every
//! register and reset value. The offsets and bit positions were checked against
//! `SPI_TypeDef` and the `SPI_*_Pos` definitions in ST's CMSIS
//! `stm32h743xx.h` (cmsis-device-h7, Apache-2.0). No emulator, driver or HAL
//! source of any licence was consulted (`ROADMAP.md` §1).
//!
//! # The register map (RM0433 §50.12)
//!
//! | Offset | Register | Reset | Here |
//! | --- | --- | --- | --- |
//! | `0x00` | `CR1` | `0x0000_0000` | `SPE`, `MASRX`, `CSTART`, `CSUSP`, `SSI` and `IOLOCK` act; `HDDIR` steers half duplex; the CRC bits are stored |
//! | `0x04` | `CR2` | `0x0000_0000` | `TSIZE` and the `TSER` extension |
//! | `0x08` | `CFG1` | `0x0007_0007` | `MBR`, `DSIZE`, `FTHLV`, `RXDMAEN`/`TXDMAEN` act; the rest is stored |
//! | `0x0c` | `CFG2` | `0x0000_0000` | `MASTER`, `COMM`, `CPOL`/`CPHA`, `LSBFRST`, `SSM`/`SSOE`/`SSIOP`/`SSOM`, `MIDI`, `MSSI` act; the rest is stored |
//! | `0x10` | `IER` | `0x0000_0000` | the eleven enables |
//! | `0x14` | `SR` | `0x0000_1002` | every flag, `RXPLVL`, `RXWNE` and `CTSIZE` |
//! | `0x18` | `IFCR` | — | write one to clear, reads zero |
//! | `0x20` | `TXDR` | — | the Tx FIFO; reads zero |
//! | `0x30` | `RXDR` | — | the Rx FIFO; writes are ignored |
//! | `0x40` | `CRCPOLY` | `0x0000_0107` | stored |
//! | `0x44`, `0x48` | `TXCRC`, `RXCRC` | `0` | read zero (see below) |
//! | `0x4c` | `UDRDR` | `0` | stored |
//! | `0x50` | `I2SCFGR` | `0` | stored |
//!
//! Every register answers 8-, 16- and 32-bit accesses; a narrow write to a
//! control register reaches its own byte lanes. On an instance with an eight
//! byte FIFO (SPI4–6, Table 422) frames stop at sixteen bits, so the top bit of
//! `DSIZE` and of `CRCSIZE` and the upper halves of `CRCPOLY` and `UDRDR` are
//! reserved and read zero.
//!
//! `CFG1` (but for its two DMA enables), `CFG2`, `CRCPOLY`, `UDRDR` and
//! `I2SCFGR` are **write protected while `SPE` is set**, and `CFG2` while
//! `IOLOCK` is too (§50.11.1, §50.11.3, §50.11.4): a write then is dropped, as
//! on the part. `TSIZE` is protected the same way; `TSER` is writable while
//! enabled, but only while it reads zero (§50.11.2).
//!
//! # The FIFOs and the packet flags
//!
//! Each direction has a byte FIFO, `fifo` bytes deep: sixteen on SPI1–3, eight
//! on SPI4–6. A frame of up to eight bits takes one byte, up to sixteen two, up
//! to twenty-four three and beyond that four (§50.4.11, "N, N/2, N/3 or N/4
//! data frames"). A **packet** is `FTHLV + 1` frames, and the flags count
//! packets rather than bytes:
//!
//! * `TXP` — room in the Tx FIFO for one more packet; for the last packet of a
//!   `TSIZE` transfer, room for what is left of it.
//! * `RXP` — a whole packet waiting in the Rx FIFO. A short last packet does
//!   not raise it; `RXWNE`/`RXPLVL` say what is left, as §50.4.13 (B) says.
//! * `DXP` — both.
//!
//! **The access width decides how many frames move** (§50.4.13, §50.11.8,
//! §50.11.9). A frame of up to eight bits is one byte of the access, up to
//! sixteen two, and beyond that the whole word: a 32-bit write to `TXDR` with
//! eight-bit frames pushes four of them, least significant byte first. An
//! access narrower than one frame is "forbidden"; here it moves nothing.
//! Surplus reads of an empty Rx FIFO return zero and surplus writes past the
//! end of a transfer are discarded, both as §50.4.11 promises.
//!
//! # A transfer (master mode)
//!
//! `SPE` enables, `CSTART` starts (§50.4.10): a transmitting master clocks a
//! frame whenever its Tx FIFO holds one, a receive-only master clocks
//! continuously. `TSIZE` frames make a transfer; when they are done `EOT` sets,
//! `CSTART` clears and the hardware slave select is released. `TSIZE = 0` is an
//! **endless** transfer, ended only by `CSUSP` or `SPE`. A non-zero `TSER` is
//! loaded into `TSIZE` when the count runs out, setting `TSERF` instead of
//! `EOT`. `TXTF` sets once `TSIZE` (+ `TSER`) frames have been written to
//! `TXDR`, and clears `TXPIE` and `DXPIE` as §50.11.6 says. `TXC` is `EOT` for
//! a sized transfer and "Tx FIFO empty and the bus idle" for an endless one.
//!
//! `CSUSP` suspends at the end of the frame in flight (`SUSP` sets, `CSTART`
//! clears). With `MASRX` a receive-only master suspends itself rather than
//! overrun when its Rx FIFO is full, and resumes when `SUSP` is cleared. A
//! frame received into a full Rx FIFO otherwise sets `OVR` and is lost, as is
//! every frame after it until `OVR` is cleared (§50.5.2).
//!
//! A frame costs `bits × 2^(MBR + 1)` ticks of the `clock` the board gives this
//! object (`spi_ker_ck`), plus `MIDI` clock periods of idle before every frame
//! but the first and `MSSI` periods before the first when `SSOE` drives the
//! select (§50.11.4).
//!
//! ## The slave select
//!
//! With `SSOE` set the master drives `NSS` (`nss`, active low or, with
//! `SSIOP`, active high): active from `CSTART` to `EOT`, `SPE` falling, and —
//! with `SSOM` and `MIDI > 1` — pulsed inactive between frames. On a
//! `transactional` link that output is the bus's chip select `cs`; a board
//! whose firmware drives the select from a GPIO uses `link = "wired"` and wires
//! the GPIO to the part. With `SSOE` clear the input decides the mode fault:
//! `SSI` under `SSM`, otherwise the `nss-in` pin. A master that sees it active
//! takes `MODF`: `SPE` and `IOLOCK` clear, `MASTER` clears, and `SPE` cannot be
//! set again until `MODF` is cleared (§50.5.2).
//!
//! ## DMA requests
//!
//! `dma-rx` is high while `RXDMAEN` and `RXP` — or, once `EOT` stands, while
//! anything is left in the Rx FIFO, which §50.4.14 says the request covers.
//! `dma-tx` is high while `TXDMAEN`, `SPE` and `TXP`, until `TXTF` — and not
//! again once `TSIZE` (+ `TSER`) frames have been taken, even after `TXTFC`:
//! the HAL's close clears `TXTF` with `SPE` and `TXDMAEN` still set, and a
//! request then would ask for a frame the transfer has no room for (#169). On an H7
//! these go to `st.dmamux` request inputs: RM0433 Table 124 has SPI1 on 37/38,
//! SPI2 on 39/40, SPI3 on 61/62, SPI4 on 83/84 and SPI5 on 85/86 (SPI6 is on
//! DMAMUX2 and the BDMA).
//!
//! Both lines are **served on demand** where an `st.dma` (or the `st.dmamux`
//! in front of one) is on the other end, as `stm32.spi`'s are: at the end of
//! the catch-up or register access that raised a request, the controller is
//! asked to serve it there and then, and the beat's access to `TXDR`/`RXDR`
//! lands at the tick the peripheral stands on. A stream waiting on this
//! peripheral then takes no controller turn, which on an H7 would otherwise
//! put a second runnable on the core's crystal for as long as it waited
//! (#203).
//!
//! # The STM32U5's SPI: `variant = "u5"`
//!
//! The U575/U585's SPI (ST **RM0456** Rev 7, chapter **68**) is the same IP
//! one revision on, so it is this class with `variant = "u5"` rather than a
//! class of its own; `"h7"` is the default. Against RM0433 §50 its register
//! map (Table 703, §68.8) differs in exactly these places, and the variant
//! has exactly these differences:
//!
//! * **No `TSER`**: `CR2` is `TSIZE[15:0]` alone (§68.8.2), so `TSERF` (`SR`
//!   bit 10) and `TSERFIE` (`IER` bit 10) are reserved and a transfer ends at
//!   `TSIZE` with `EOT`.
//! * **`CFG1.BPASS`** (bit 31, §68.8.3): the master clock bypasses the
//!   prescaler, so a bit costs one tick of `spi_ker_ck` rather than
//!   `2^(MBR + 1)`. `UDRDET` (12:11) is gone. On a `wired` link a bit cannot
//!   be shorter than its two edges, so there a bypassed bit costs two ticks.
//! * **`CFG2.RDIOM`/`RDIOP`** (13, 14): the RDY pin's management and
//!   polarity, stored. No RDY input is modelled; the slave is always ready,
//!   which is what `RDIOM = 0` says anyway.
//! * **`SPI_AUTOCR`** at `0x1C` (§68.8.8): `TRIGSEL[3:0]`, `TRIGPOL` and
//!   `TRIGEN`, the first two writable only while `SPE = 0`. Stored: no
//!   `spi_trg` line is wired, so `CSTART` is never triggered by hardware.
//! * **No I²S**: `I2SCFGR` at `0x50` reads zero and ignores writes.
//!
//! Table 696 gives SPI1 and SPI2 the full set — sixteen-byte FIFOs, 4- to
//! 32-bit frames, `TSIZE` to 65535 — and **SPI3 the limited one**, which a
//! board writes as `fifo = 8`: an eight-byte FIFO, frames of 8 or 16 bits
//! only (`DSIZE[2:0]` and `CRCSIZE[2:0]` "fixed to 1", their bit 4 reserved),
//! `FTHLV` up to four frames, `TSIZE` to 1023, and no `CTSIZE` (it reads
//! zero).
//!
//! The DMA requests are the H7's. On a U5 they go straight to GPDMA1:
//! RM0456 Table 137 has SPI1 on requests 6/7, SPI2 on 8/9 and SPI3 on 10/11
//! (rx/tx). The snapshot of a `"u5"` block carries `AUTOCR` where an H7's
//! carries `I2SCFGR`, so neither encoding moved.
//!
//! # Both link models
//!
//! `link` is required, as for every SPI master in the tree
//! (`docs/buses/low-speed.md`). `transactional` hands each frame to the named
//! [`SpiBus`] at the frame's end; `wired` drives `sck`, `mosi` and `nss` an
//! edge at a time and samples `miso`. The frame takes the same time either
//! way.
//!
//! ## Frame-level delivery on a wired link
//!
//! A wired edge is a scheduler event only where something might watch it.
//! When every party on the nets is one of the SPI fabric's own slave pins,
//! of a part that cares only in what order its levels came
//! ([`crate::bus::spi`], *Frame-level delivery on a wired link*, and
//! [`frame_peers`]), the block publishes the frame's end as its event and,
//! whenever it is caught up, drives every edge that has fallen due, in order,
//! exactly as it would one wake-up at a time — `stm32.spi`'s rule, which
//! this block follows to the letter. A part's chip select on a GPIO catches
//! the block up before it moves (`SlavePins::catch_up`), and on a round
//! another runnable takes turns in on the same crystal
//! ([`LazyHandle::crowded`]) the edges are events again. A NOR flash whose
//! select a GPIO drives (#219) was a scheduler round per `SCK` edge, which
//! at `MBR` = /2 is one per kernel clock tick.
//!
//! ## A frame nobody hears is no event
//!
//! A frame's end moves the FIFOs, the packet flags and `CTSIZE`, and a
//! register read catches the block up to its reader first. So with frames
//! delivered whole, nothing on the link that anything but this block can
//! look at (`SpiSlave::seen_only_through_master`), every `IER` enable and
//! both DMA enables clear, the end is only where a read next answers
//! differently (`Device::next_read_change_tick`), again as `stm32.spi` has
//! it. A driver polling a NOR's status register with its chip select on a
//! GPIO (#219) is that case: the flash takes each frame at the next poll,
//! or at the select's edge, and a round no longer ends at every frame.
//!
//! # The clock gate
//!
//! `enable` and `reset` are this instance's `RCC_APBxENR`/`RCC_APBxRSTR` bits
//! (SPI1/4/5 on APB2, SPI2/3 on APB1L, SPI6 on APB4), with
//! [`gate`]'s rules: a gated block reads zero, drops writes and
//! shifts nothing; `reset` puts the register file back.
//!
//! # What is not modelled, and says so
//!
//! * **Slave mode.** With `MASTER` clear the block configures and reports but
//!   clocks nothing; `UDR`, `UDRCFG`/`UDRDET` and `UDRDR` are therefore stored
//!   and inert, and `UDR` never sets.
//! * **The CRC.** `CRCEN`, `CRCSIZE`, `CRCPOLY` and the init-pattern bits are
//!   stored; no CRC frame is sent, `TXCRC`/`RXCRC` read zero and `CRCE` never
//!   sets.
//! * **I²S and the TI frame format** (`I2SCFGR`, `SP`): stored; `TIFRE` never
//!   sets.
//! * `IOSWP` and `AFCNTR` are pin-level and stored: which pad is MOSI is the
//!   board's wiring.
//!
//! `no_std + alloc`, no `unsafe`, no dependencies.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{
    BitOrder, ChipSelect, Format, Link, MAX_CHIP_SELECTS, MasterNets, Mode, SpiBus, SpiUpstream,
    buses, frame_end_heard, frame_peers,
};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU8, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
#[cfg(feature = "dev-stm32-dma")]
use crate::dev::stm32::dma::OnDemand;
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "stm32.spi-h7";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the block decodes: RM0433 Table 8 gives each SPI a
/// kilobyte, and everything past `I2SCFGR` reads zero.
pub const REGISTER_BYTES: u64 = 0x400;

// Register offsets, RM0433 §50.12 and `SPI_TypeDef`.
const CR1: u64 = 0x00;
const CR2: u64 = 0x04;
const CFG1: u64 = 0x08;
const CFG2: u64 = 0x0c;
const IER: u64 = 0x10;
const SR: u64 = 0x14;
const IFCR: u64 = 0x18;
const TXDR: u64 = 0x20;
const RXDR: u64 = 0x30;
const CRCPOLY: u64 = 0x40;
const TXCRC: u64 = 0x44;
const RXCRC: u64 = 0x48;
const UDRDR: u64 = 0x4c;
const I2SCFGR: u64 = 0x50;

// `CR1`, §50.11.1.
const CR1_SPE: u32 = 1 << 0;
const CR1_MASRX: u32 = 1 << 8;
const CR1_CSTART: u32 = 1 << 9;
const CR1_CSUSP: u32 = 1 << 10;
const CR1_HDDIR: u32 = 1 << 11;
const CR1_SSI: u32 = 1 << 12;
const CR1_CRC33_17: u32 = 1 << 13;
const CR1_RCRCINI: u32 = 1 << 14;
const CR1_TCRCINI: u32 = 1 << 15;
const CR1_IOLOCK: u32 = 1 << 16;
/// The `CR1` bits that are plain storage.
const CR1_STORED: u32 = CR1_MASRX | CR1_HDDIR | CR1_SSI | CR1_CRC33_17 | CR1_RCRCINI | CR1_TCRCINI;

// `CFG1`, §50.11.3.
const CFG1_DSIZE_MASK: u32 = 0x1f;
/// `CFG1.BPASS` on a U5 (RM0456 §68.8.3): the prescaler is bypassed.
const CFG1_BPASS: u32 = 1 << 31;
/// Every defined `CFG1` bit on a U5: `BPASS`, `MBR`, `CRCEN`, `CRCSIZE`, the
/// DMA enables, `UDRCFG`, `FTHLV`, `DSIZE` (§68.8.3).
const CFG1_MASK_U5: u32 = 0xf05f_c3ff;
const CFG1_FTHLV_SHIFT: u32 = 5;
const CFG1_RXDMAEN: u32 = 1 << 14;
const CFG1_TXDMAEN: u32 = 1 << 15;
const CFG1_CRCSIZE_SHIFT: u32 = 16;
const CFG1_MBR_SHIFT: u32 = 28;
/// Every defined `CFG1` bit: `MBR`, `CRCEN`, `CRCSIZE`, the DMA enables,
/// `UDRDET`, `UDRCFG`, `FTHLV`, `DSIZE`.
const CFG1_MASK: u32 = 0x705f_dfff;
/// `DSIZE` = 7 (eight bits) and `CRCSIZE` = 7.
const CFG1_RESET: u32 = 0x0007_0007;

// `CFG2`, §50.11.4.
const CFG2_MSSI_MASK: u32 = 0xf;
const CFG2_MIDI_SHIFT: u32 = 4;
const CFG2_COMM_SHIFT: u32 = 17;
const CFG2_MASTER: u32 = 1 << 22;
const CFG2_LSBFRST: u32 = 1 << 23;
const CFG2_CPHA: u32 = 1 << 24;
const CFG2_CPOL: u32 = 1 << 25;
const CFG2_SSM: u32 = 1 << 26;
const CFG2_SSIOP: u32 = 1 << 28;
const CFG2_SSOE: u32 = 1 << 29;
const CFG2_SSOM: u32 = 1 << 30;
/// Every defined `CFG2` bit.
const CFG2_MASK: u32 = 0xf7fe_80ff;
/// Every defined `CFG2` bit on a U5: the H7's plus `RDIOM` (13) and `RDIOP`
/// (14), RM0456 §68.8.4.
const CFG2_MASK_U5: u32 = 0xf7fe_e0ff;

/// `SPI_AUTOCR`'s offset, a U5 register (RM0456 §68.8.8).
const AUTOCR: u64 = 0x1c;
/// `TRIGSEL[3:0]`, `TRIGPOL` and `TRIGEN`.
const AUTOCR_MASK: u32 = 0x003f_0000;
/// `TRIGSEL` and `TRIGPOL`: "can be written only when SPE = 0".
const AUTOCR_SPE_LOCKED: u32 = 0x001f_0000;

/// `COMM`: full duplex.
const COMM_FULL: u32 = 0;
/// `COMM`: simplex transmitter.
const COMM_TX: u32 = 1;
/// `COMM`: simplex receiver.
const COMM_RX: u32 = 2;

// `SR`, §50.11.6, and `IER`, §50.11.5: enable bit *n* masks flag bit *n* for
// the eleven flags at 10:0, and `EOTIE` also covers `SUSP` and `TXC`.
const SR_RXP: u32 = 1 << 0;
const SR_TXP: u32 = 1 << 1;
const SR_DXP: u32 = 1 << 2;
const SR_EOT: u32 = 1 << 3;
const SR_TXTF: u32 = 1 << 4;
const SR_UDR: u32 = 1 << 5;
const SR_OVR: u32 = 1 << 6;
const SR_CRCE: u32 = 1 << 7;
const SR_MODF: u32 = 1 << 9;
const SR_TSERF: u32 = 1 << 10;
const SR_SUSP: u32 = 1 << 11;
const SR_TXC: u32 = 1 << 12;
const SR_RXPLVL_SHIFT: u32 = 13;
const SR_RXWNE: u32 = 1 << 15;
const SR_CTSIZE_SHIFT: u32 = 16;
/// The flags that stand until software clears them through `IFCR`.
const SR_STICKY: u32 =
    SR_EOT | SR_TXTF | SR_UDR | SR_OVR | SR_CRCE | (1 << 8) | SR_MODF | SR_TSERF | SR_SUSP;

const IER_TXPIE: u32 = 1 << 1;
const IER_DXPIE: u32 = 1 << 2;
const IER_EOTIE: u32 = 1 << 3;
const IER_MASK: u32 = 0x7ff;
/// A U5's `IER`: no `TSERFIE` (RM0456 §68.8.5).
const IER_MASK_U5: u32 = 0x3ff;

/// `IFCR` bits 11:3, which clear the `SR` bits in the same places.
const IFCR_MASK: u32 = 0xff8;

/// `CRCPOLY`'s reset value (§50.11.10).
const CRCPOLY_RESET: u32 = 0x107;
/// The defined `I2SCFGR` bits, from the `SPI_I2SCFGR_*_Pos` definitions.
const I2SCFGR_MASK: u32 = 0x03ff_7fbf;

/// "Nothing scheduled".
const NO_EVENT: u64 = u64::MAX;

/// [`Shared::delivery`] before the wiring has been looked at.
const DELIVERY_UNKNOWN: u8 = 0;
/// One scheduler event per wired edge.
const DELIVERY_EDGES: u8 = 1;
/// A wired frame's edges fall due unwatched and are driven at catch-up
/// (module docs, *Frame-level delivery on a wired link*).
const DELIVERY_FRAMES: u8 = 2;

/// Whose revision of the IP.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum Variant {
    /// The STM32H742/743/753's (RM0433 §50). The default.
    #[default]
    H7,
    /// The STM32U575/U585's (RM0456 §68): no `TSER`, `BPASS`, `RDIOM`/`RDIOP`,
    /// `AUTOCR`, no I²S.
    U5,
}

impl Variant {
    /// Every spelling a machine file may write.
    pub const NAMES: &'static [&'static str] = &["h7", "u5"];

    /// The spelling a machine file writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Variant::H7 => "h7",
            Variant::U5 => "u5",
        }
    }

    /// The variant a machine file names, or `None`.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Variant> {
        match name {
            "h7" => Some(Variant::H7),
            "u5" => Some(Variant::U5),
            _ => None,
        }
    }
}

/// The pin names a machine description wires.
pub mod pin {
    /// The serial clock this master drives, on a `wired` link.
    pub const SCK: &str = "sck";
    /// Data out, on a `wired` link.
    pub const MOSI: &str = "mosi";
    /// Data in, on a `wired` link.
    pub const MISO: &str = "miso";
    /// The slave-select output `SSOE` drives.
    pub const NSS: &str = "nss";
    /// The slave-select pad as an input, for the mode fault.
    pub const NSS_IN: &str = "nss-in";
    /// The global interrupt.
    pub const IRQ: &str = "irq";
    /// The receive DMA request.
    pub const DMA_RX: &str = "dma-rx";
    /// The transmit DMA request.
    pub const DMA_TX: &str = "dma-tx";
    #[doc(hidden)]
    pub const MISO_LINE: u32 = 0;
    #[doc(hidden)]
    pub const NSS_IN_LINE: u32 = 1;
}

// ---------------------------------------------------------------------------
// the register file
// ---------------------------------------------------------------------------

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// The FIFO depth in bytes. Construction, not chip state.
    fifo: u8,
    /// Whether this is the U5's revision. Construction, not chip state.
    u5: bool,
    /// Domain ticks simulated.
    ticks: u64,
    cr1: u32,
    cr2: u32,
    cfg1: u32,
    cfg2: u32,
    ier: u32,
    /// The sticky half of `SR`; the rest is computed from the FIFOs.
    flags: u32,
    crcpoly: u32,
    udrdr: u32,
    i2scfgr: u32,
    /// `AUTOCR`, a U5 register (zero on an H7).
    autocr: u32,
    tx_fifo: Vec<u32>,
    rx_fifo: Vec<u32>,
    /// Frames left in the current `TSIZE` session (`CTSIZE`).
    ctsize: u32,
    /// `TSIZE` plus every `TSER` accepted since enable: the frames `TXDR` will
    /// take before `TXTF`. Zero for an endless transfer.
    total: u32,
    /// Frames `TXDR` has accepted since enable.
    accepted: u32,
    /// Whether the running session started with `TSIZE = 0`.
    endless: bool,
    /// Whether the next frame is the session's first (for `MSSI`).
    first: bool,
    /// A `CSUSP` waiting for the frame in flight to end.
    csusp: bool,
    /// A frame is shifting.
    busy: bool,
    /// The frame going out.
    tx: u32,
    /// The tick its first half period begins on.
    started: u64,
    /// Wired edges driven so far.
    edges: u32,
    /// Wired bits sampled so far.
    shift_in: u32,
    /// Whether the slave-select output is active.
    nss_active: bool,
    /// The `nss-in` pad, as another device drives it. Not saved.
    nss_in: Level,
}

impl State {
    fn new(fifo: u8, variant: Variant) -> State {
        State {
            fifo,
            u5: variant == Variant::U5,
            ticks: 0,
            cr1: 0,
            cr2: 0,
            cfg1: CFG1_RESET,
            cfg2: 0,
            ier: 0,
            flags: 0,
            crcpoly: CRCPOLY_RESET,
            udrdr: 0,
            i2scfgr: 0,
            autocr: 0,
            tx_fifo: Vec::new(),
            rx_fifo: Vec::new(),
            ctsize: 0,
            total: 0,
            accepted: 0,
            endless: false,
            first: true,
            csusp: false,
            busy: false,
            tx: 0,
            started: 0,
            edges: 0,
            shift_in: 0,
            nss_active: false,
            nss_in: Level::High,
        }
    }

    /// Whether frames run to 32 bits (Table 422: the sixteen-byte FIFOs).
    fn wide(&self) -> bool {
        self.fifo >= 16
    }

    fn enabled(&self) -> bool {
        self.cr1 & CR1_SPE != 0
    }

    fn master(&self) -> bool {
        self.cfg2 & CFG2_MASTER != 0
    }

    /// Bits in one frame: `DSIZE + 1`, never fewer than four (codes below
    /// `00011` are "not used", §50.11.3).
    fn bits(&self) -> u8 {
        let max = if self.wide() { 0x1f } else { 0x0f };
        let code = (self.cfg1 & CFG1_DSIZE_MASK).min(max) as u8;
        (code + 1).max(4)
    }

    /// Bytes of a data-register access one frame takes (§50.4.13).
    fn access_bytes(&self) -> usize {
        match self.bits() {
            0..=8 => 1,
            9..=16 => 2,
            _ => 4,
        }
    }

    /// Bytes of FIFO one frame occupies (§50.4.11).
    fn fifo_frame_bytes(&self) -> usize {
        usize::from(self.bits()).div_ceil(8)
    }

    /// Frames each FIFO holds at the current size.
    fn capacity(&self) -> usize {
        usize::from(self.fifo) / self.fifo_frame_bytes()
    }

    /// Frames in a packet: `FTHLV + 1`.
    fn packet(&self) -> usize {
        (((self.cfg1 >> CFG1_FTHLV_SHIFT) & 0xf) + 1) as usize
    }

    fn comm(&self) -> u32 {
        (self.cfg2 >> CFG2_COMM_SHIFT) & 3
    }

    /// Whether frames go out of the Tx FIFO: full duplex, simplex transmit,
    /// or half duplex with `HDDIR` set.
    fn transmits(&self) -> bool {
        match self.comm() {
            COMM_FULL | COMM_TX => true,
            COMM_RX => false,
            _ => self.cr1 & CR1_HDDIR != 0,
        }
    }

    /// Whether received frames land in the Rx FIFO.
    fn receives(&self) -> bool {
        match self.comm() {
            COMM_FULL | COMM_RX => true,
            COMM_TX => false,
            _ => self.cr1 & CR1_HDDIR == 0,
        }
    }

    /// An `SCK` period in domain ticks: the divisor is `2^(MBR + 1)`, or one
    /// with a U5's `BPASS`.
    fn period(&self) -> u64 {
        if self.cfg1 & CFG1_BPASS != 0 {
            1
        } else {
            2u64 << ((self.cfg1 >> CFG1_MBR_SHIFT) & 7)
        }
    }

    /// Half an `SCK` period in domain ticks, for the wired link's edges: never
    /// less than one, so a bypassed bit takes two ticks there.
    fn half(&self) -> u64 {
        (self.period() / 2).max(1)
    }

    /// Whether this is a U5's limited instance (SPI3, RM0456 Table 696).
    fn limited(&self) -> bool {
        self.u5 && !self.wide()
    }

    /// `TSIZE`'s width: ten bits on a U5's limited instance, sixteen otherwise.
    fn tsize_mask(&self) -> u32 {
        if self.limited() { 0x3ff } else { 0xffff }
    }

    /// `TSER`, an H7 field; a U5 has none.
    fn tser(&self) -> u32 {
        if self.u5 { 0 } else { self.cr2 >> 16 }
    }

    /// `IER`'s defined bits.
    fn ier_mask(&self) -> u32 {
        if self.u5 { IER_MASK_U5 } else { IER_MASK }
    }

    fn format(&self) -> Format {
        Format::new(
            Mode::from_cpol_cpha(self.cfg2 & CFG2_CPOL != 0, self.cfg2 & CFG2_CPHA != 0),
            self.bits(),
            if self.cfg2 & CFG2_LSBFRST != 0 {
                BitOrder::LsbFirst
            } else {
                BitOrder::MsbFirst
            },
        )
    }

    /// The tick a transactional frame ends on.
    fn end_tick(&self) -> u64 {
        self.started
            .saturating_add(u64::from(self.bits()) * self.period())
    }

    /// Frames the next `TXP` asks room for.
    fn tx_needed(&self) -> usize {
        let packet = self.packet();
        if self.total == 0 {
            return packet;
        }
        match self.total.saturating_sub(self.accepted) as usize {
            0 => packet,
            left => left.min(packet),
        }
    }

    fn txp(&self) -> bool {
        if !self.enabled() {
            // The reset value, `0x1002`, has it set.
            return true;
        }
        self.capacity().saturating_sub(self.tx_fifo.len()) >= self.tx_needed()
    }

    fn rxp(&self) -> bool {
        self.enabled() && self.rx_fifo.len() >= self.packet()
    }

    /// `SR` as software reads it.
    fn sr(&self) -> u32 {
        let mut sr = self.flags & SR_STICKY;
        let txp = self.txp();
        let rxp = self.rxp();
        if txp {
            sr |= SR_TXP;
        }
        if rxp {
            sr |= SR_RXP;
        }
        if txp && rxp {
            sr |= SR_DXP;
        }
        let txc = if self.total == 0 {
            !self.busy && self.tx_fifo.is_empty()
        } else {
            self.flags & SR_EOT != 0
        };
        if txc {
            sr |= SR_TXC;
        }
        let rx_bytes = self.rx_fifo.len() * self.fifo_frame_bytes();
        if rx_bytes >= 4 {
            sr |= SR_RXWNE;
        } else if self.bits() <= 16 {
            sr |= (self.rx_fifo.len().min(3) as u32) << SR_RXPLVL_SHIFT;
        }
        if self.limited() {
            // "CTSIZE[15:0] bits are not available in instances with limited
            // set of features" (RM0456 §68.8.6).
            return sr;
        }
        sr | ((self.ctsize & 0xffff) << SR_CTSIZE_SHIFT)
    }

    /// The interrupt output.
    fn irq(&self) -> bool {
        let sr = self.sr();
        sr & self.ier & self.ier_mask() != 0
            || (self.ier & IER_EOTIE != 0 && sr & (SR_SUSP | SR_TXC) != 0)
    }

    /// The two DMA request levels, `(rx, tx)`.
    fn dma(&self) -> (bool, bool) {
        let rx = self.cfg1 & CFG1_RXDMAEN != 0
            && (self.rxp() || (self.flags & SR_EOT != 0 && !self.rx_fifo.is_empty()));
        let tx = self.cfg1 & CFG1_TXDMAEN != 0
            && self.enabled()
            && self.flags & SR_TXTF == 0
            && (self.total == 0 || self.accepted < self.total)
            && self.txp();
        (rx, tx)
    }

    /// Whether the slave-select *input* is active (§50.4.7).
    fn nss_input_active(&self) -> bool {
        let high = if self.cfg2 & CFG2_SSM != 0 {
            self.cr1 & CR1_SSI != 0
        } else {
            self.nss_in.is_high()
        };
        high == (self.cfg2 & CFG2_SSIOP != 0)
    }

    /// Whether an enabled master is to take a mode fault now (§50.5.2). Not
    /// while it drives the select itself: "the NSS signal input is forced to
    /// non active state internally" (§50.11.4, `SSM`).
    fn mode_fault_due(&self) -> bool {
        self.enabled()
            && self.master()
            && !(self.cfg2 & CFG2_SSM == 0 && self.cfg2 & CFG2_SSOE != 0)
            && self.nss_input_active()
    }

    /// Whether a frame could begin at this tick.
    fn could_begin(&self) -> bool {
        if self.busy
            || !self.enabled()
            || !self.master()
            || self.cr1 & CR1_CSTART == 0
            || self.flags & (SR_SUSP | SR_MODF) != 0
            || (!self.endless && self.ctsize == 0)
        {
            return false;
        }
        !self.transmits() || !self.tx_fifo.is_empty()
    }

    /// The bit of `tx` that goes out for bit index `n`.
    fn tx_bit(&self, n: u32) -> Level {
        let bits = u32::from(self.bits());
        let bit = if self.cfg2 & CFG2_LSBFRST != 0 {
            (self.tx >> n) & 1
        } else {
            (self.tx >> (bits - 1 - n)) & 1
        };
        Level::from_bool(bit != 0)
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An STM32H7 SPI peripheral (RM0433 §50).
#[derive(Debug)]
pub struct Stm32SpiH7 {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The input pins, kept alive here because a net refers to its sinks
    /// weakly; not in [`Shared`], which they hold.
    sinks: Mutex<Vec<Arc<InputSink>>>,
}

#[derive(Debug, Default)]
struct Pins {
    sck: Option<WireSource>,
    mosi: Option<WireSource>,
    nss: Option<WireSource>,
    irq: Option<WireSource>,
    dma_rx: Option<WireSource>,
    dma_tx: Option<WireSource>,
}

struct Shared {
    state: Mutex<State>,
    fifo: u8,
    variant: Variant,
    link: Link,
    bus: Option<Arc<SpiBus>>,
    cs: ChipSelect,
    ticks: AtomicU64,
    /// The tick the next edge or frame end falls on, or [`NO_EVENT`].
    next_event: AtomicU64,
    /// The same with a wired frame's edges left to fall due: the frame's
    /// end. What [`Device::next_event_tick`] answers when frames are
    /// delivered whole and the round is not crowded
    /// ([`Shared::scheduled_event`]).
    next_frame: AtomicU64,
    /// Whether nothing hears a frame end at its instant but a register read:
    /// no `IER` enable and neither DMA enable, as the last publish found
    /// them (module docs, *A frame nobody hears is no event*).
    quiet: AtomicBool,
    /// Whether anything on the link hears a frame's end: any transactional
    /// link, a wired one delivered edge by edge, or a part a frame-level
    /// wired one reaches that something besides this block can look at
    /// (`bus::spi::frame_end_heard`). Derived, decided with `delivery`.
    listened: AtomicBool,
    /// Whether this round's turn-taking makes every instant behaviour
    /// ([`LazyHandle::crowded`]), kept by the scheduler
    /// ([`LazyHandle::mirror_crowded`]).
    crowded: Arc<AtomicBool>,
    /// How a wired frame's edges reach the nets: `DELIVERY_*`. Derived from
    /// the wiring ([`Shared::decide`]), never saved.
    delivery: AtomicU8,
    /// Keep one event per edge whatever the wiring allows
    /// ([`Stm32SpiH7::deliver_per_edge`]).
    per_edge: AtomicBool,
    /// Itself, weakly, to name as the upstream of the parts it clocks a frame
    /// at a time ([`crate::bus::spi::SlavePins::set_upstream`]).
    this: Weak<Shared>,
    /// The drivers of the `miso` input, as the realizer named them.
    miso_sources: Mutex<Vec<WireId>>,
    miso: AtomicBool,
    /// The levels last driven on `irq`, `dma-rx` and `dma-tx`.
    irq_level: AtomicBool,
    rx_level: AtomicBool,
    tx_level: AtomicBool,
    pins: Mutex<Pins>,
    lazy: Mutex<Option<LazyHandle>>,
    gate: ClockGate,
    /// Whether [`Shared::advance_to`] is running.
    advancing: AtomicBool,
    /// The handles of the DMA controllers that serve `dma-rx` and `dma-tx`
    /// on demand, `(rx, tx)` ([`Shared::claim_on_demand`]). Wiring, never
    /// saved.
    #[cfg(feature = "dev-stm32-dma")]
    demand: Mutex<(Vec<OnDemand>, Vec<OnDemand>)>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("fifo", &self.fifo)
            .field("variant", &self.variant)
            .field("link", &self.link)
            .field("cs", &self.cs);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state).finish(),
            None => s.field("state", &"<in use>").finish(),
        }
    }
}

impl Stm32SpiH7 {
    /// Validate `props` and build the peripheral.
    ///
    /// Properties:
    ///
    /// * `link` — `"transactional"` or `"wired"`. Required.
    /// * `bus` — the named [`SpiBus`] this master drives; required for
    ///   `transactional`.
    /// * `cs` — the chip select on that bus the `NSS` output stands for
    ///   (default 0).
    /// * `fifo` — the FIFO depth in bytes, 16 (SPI1–3, frames to 32 bits) or 8
    ///   (SPI4–6, frames to 16 bits). Default 16. RM0433 Table 422. On a U5,
    ///   8 is the limited instance, SPI3 (RM0456 Table 696).
    /// * `variant` — `"h7"` (default) or `"u5"`; see [`Variant`].
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or missing property,
    /// [`Error::Config`] for an unknown `link`, a `transactional` link with no
    /// bus, or a `fifo` other than 8 or 16.
    pub fn new(props: &Props) -> Result<Stm32SpiH7> {
        let mut r = props.reader();
        let link_name = r.require_str("link")?.to_string();
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs = r.or_range("cs", 0u64, 0..=(MAX_CHIP_SELECTS as u64 - 1))?;
        let fifo: u64 = r.or("fifo", 16)?;
        let variant_name = r.or_str("variant", "h7")?.to_string();
        r.finish()?;
        let variant = Variant::from_name(&variant_name).ok_or_else(|| Error::Config {
            at: String::from(CLASS_NAME),
            message: alloc::format!(
                "`variant` is `{variant_name}`; it must be one of {:?}",
                Variant::NAMES
            ),
        })?;
        let link = Link::from_name(&link_name).ok_or_else(|| Error::Config {
            at: String::from(CLASS_NAME),
            message: alloc::format!(
                "`link` is `{link_name}`; it must be one of {:?}",
                Link::NAMES
            ),
        })?;
        if fifo != 8 && fifo != 16 {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: alloc::format!(
                    "`fifo` is {fifo}; an SPI of this IP has a 16-byte (H7 SPI1-3, U5 SPI1-2) or \
                     an 8-byte (H7 SPI4-6, U5 SPI3) FIFO"
                ),
            });
        }
        if link == Link::Transactional && bus_name.is_none() {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: String::from(
                    "a `transactional` SPI master reaches its slaves through a named bus; give \
                     it `bus = \"spi1\"` and name the same bus on each slave",
                ),
            });
        }
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        Ok(Stm32SpiH7::with_variant(
            link,
            bus,
            ChipSelect(cs as u8),
            fifo as u8,
            variant,
        ))
    }

    /// A peripheral on a bus the caller already holds, with a `fifo`-byte FIFO
    /// (8 or 16; anything else is taken as 16).
    #[must_use]
    pub fn with_bus(link: Link, bus: Option<Arc<SpiBus>>, cs: ChipSelect, fifo: u8) -> Stm32SpiH7 {
        Stm32SpiH7::with_variant(link, bus, cs, fifo, Variant::H7)
    }

    /// [`Stm32SpiH7::with_bus`] for a given [`Variant`].
    #[must_use]
    pub fn with_variant(
        link: Link,
        bus: Option<Arc<SpiBus>>,
        cs: ChipSelect,
        fifo: u8,
        variant: Variant,
    ) -> Stm32SpiH7 {
        let fifo = if fifo == 8 { 8 } else { 16 };
        let shared = Arc::new_cyclic(|this| Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::new(fifo, variant)),
            fifo,
            variant,
            link,
            bus,
            cs,
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            next_frame: AtomicU64::new(NO_EVENT),
            quiet: AtomicBool::new(true),
            listened: AtomicBool::new(true),
            crowded: Arc::new(AtomicBool::new(false)),
            delivery: AtomicU8::new(DELIVERY_UNKNOWN),
            per_edge: AtomicBool::new(false),
            this: Weak::clone(this),
            miso_sources: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            miso: AtomicBool::new(true),
            irq_level: AtomicBool::new(false),
            rx_level: AtomicBool::new(false),
            tx_level: AtomicBool::new(false),
            pins: Mutex::with_rank(LockRank::WIRE, Pins::default()),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            gate: ClockGate::new(),
            advancing: AtomicBool::new(false),
            #[cfg(feature = "dev-stm32-dma")]
            demand: Mutex::with_rank(LockRank::LEAF, (Vec::new(), Vec::new())),
        });
        let port = Arc::new(RegisterBlock {
            shared: Arc::clone(&shared),
        });
        let region = Arc::new(Region::io(
            "stm32-spi-h7",
            REGISTER_BYTES,
            port as Arc<dyn MemOps>,
        ));
        Stm32SpiH7 {
            shared,
            region,
            sinks: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        }
    }

    /// How this peripheral carries a frame.
    #[must_use]
    pub fn link(&self) -> Link {
        self.shared.link
    }

    /// The FIFO depth in bytes.
    #[must_use]
    pub fn fifo(&self) -> u8 {
        self.shared.fifo
    }

    /// `SR` as the guest would read it, without side effects.
    #[must_use]
    pub fn status(&self) -> u32 {
        self.shared.state.lock().sr()
    }

    /// Whether the interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.shared.state.lock().irq()
    }

    /// The DMA request levels, `(rx, tx)`.
    #[must_use]
    pub fn dma_requesting(&self) -> (bool, bool) {
        self.shared.state.lock().dma()
    }

    /// Domain ticks simulated.
    #[must_use]
    pub fn ticks(&self) -> u64 {
        self.shared.ticks.load(Ordering::Relaxed)
    }

    /// Run the peripheral until `target` domain ticks have passed in total.
    pub fn advance_to(&self, target: u64) {
        self.shared.advance_to(target);
    }

    /// Keep a wired link at one scheduler event per edge even where the
    /// wiring would let a frame be one (`on`), or let the wiring decide again
    /// (`!on`).
    ///
    /// What a test comparing the two deliveries flips; a machine never needs
    /// to, because the two are the same to everything on the board (module
    /// docs, *Frame-level delivery on a wired link*). Derived, so not in a
    /// snapshot.
    pub fn deliver_per_edge(&self, on: bool) {
        self.shared.per_edge.store(on, Ordering::Relaxed);
        self.shared.redecide();
    }

    /// Whether a wired frame is currently one scheduler event rather than one
    /// per edge: the wiring lets nothing see an edge, and no other runnable
    /// takes turns on the crystal this round.
    #[must_use]
    pub fn frame_level(&self) -> bool {
        self.shared.decide();
        self.shared.frames_whole()
    }
}

// ---------------------------------------------------------------------------
// the engine
// ---------------------------------------------------------------------------

/// `SCK` and `MOSI`, looked up at the first edge a catch-up drives rather
/// than at every one: a wired frame is sixteen edges and more.
#[derive(Default)]
struct EdgePorts(Option<(Option<WireSource>, Option<WireSource>)>);

/// A wire or bus action, performed once the state lock is released.
#[derive(Debug, Clone, Copy)]
enum Out {
    Sck(Level),
    Mosi(Level),
    /// The slave select goes active (`true`) or inactive.
    Nss(bool),
    /// `SSOM`'s inactive pulse between two frames.
    NssPulse,
}

impl Shared {
    fn publish(&self, state: &State) {
        self.ticks.store(state.ticks, Ordering::Relaxed);
        let (edge, frame) = self.next_events(state);
        self.next_event.store(edge, Ordering::Relaxed);
        self.next_frame.store(frame, Ordering::Relaxed);
        self.quiet.store(
            state.ier & state.ier_mask() == 0 && state.cfg1 & (CFG1_RXDMAEN | CFG1_TXDMAEN) == 0,
            Ordering::Relaxed,
        );
    }

    /// The tick the next thing happens on, or [`NO_EVENT`], as `(edge,
    /// frame)`: a wired frame's next edge and its end, which
    /// [`Shared::scheduled_event`] chooses between. A transactional frame
    /// has no edges in time, so both are its end.
    fn next_events(&self, state: &State) -> (u64, u64) {
        let floor = state.ticks.saturating_add(1);
        if !state.busy {
            let next = if state.could_begin() { floor } else { NO_EVENT };
            return (next, next);
        }
        match self.link {
            Link::Transactional => {
                let end = state.end_tick().max(floor);
                (end, end)
            }
            Link::Wired => {
                let half = state.half();
                let edge = state
                    .started
                    .saturating_add((u64::from(state.edges) + 1) * half)
                    .max(floor);
                let end = state
                    .started
                    .saturating_add(2 * u64::from(state.bits()) * half)
                    .max(floor);
                (edge, end)
            }
        }
    }

    /// Whether this round may let a wired frame's edges fall due unwatched:
    /// the wiring allows it and no other runnable takes turns on the crystal
    /// (module docs, *Frame-level delivery on a wired link*).
    fn frames_whole(&self) -> bool {
        self.delivery.load(Ordering::Relaxed) == DELIVERY_FRAMES
            && !self.crowded.load(Ordering::Relaxed)
    }

    /// The next event the scheduler is to bound a round with: the frame's
    /// end when its edges may fall due unwatched, the next edge otherwise —
    /// and none at all where nothing but a register read hears the end
    /// (module docs, *A frame nobody hears is no event*).
    fn scheduled_event(&self) -> u64 {
        if self.frames_whole() {
            if !self.listened.load(Ordering::Relaxed) && self.quiet.load(Ordering::Relaxed) {
                return NO_EVENT;
            }
            self.next_frame.load(Ordering::Relaxed)
        } else {
            self.next_event.load(Ordering::Relaxed)
        }
    }

    /// Where a read of the block may next answer differently: the event the
    /// round is bounded by, or — where a frame's end is no event — that end.
    fn read_change(&self) -> u64 {
        if self.frames_whole() {
            self.next_frame.load(Ordering::Relaxed)
        } else {
            self.next_event.load(Ordering::Relaxed)
        }
    }

    /// Decide again how frames are delivered, and republish the event.
    fn redecide(&self) {
        self.delivery.store(DELIVERY_UNKNOWN, Ordering::Relaxed);
        self.decide();
        {
            let state = self.state.lock();
            self.publish(&state);
        }
        // The event may have moved with the delivery, and nothing reached
        // the block through its handle to say so
        // (`Device::quiet_between_events`).
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }

    /// Decide how a wired frame's edges reach the nets, if that is not
    /// decided yet. Called with no lock of ours held.
    ///
    /// Frame-level when [`frame_peers`] passes the nets this peripheral
    /// drives and listens on, and it has not been told to keep to edges; the
    /// parts it then clocks are told to catch it up before acting on a pin it
    /// does not drive. A transactional link has no edges and decides nothing.
    fn decide(&self) {
        if self.delivery.load(Ordering::Relaxed) != DELIVERY_UNKNOWN {
            return;
        }
        let peers = if self.link == Link::Wired && !self.per_edge.load(Ordering::Relaxed) {
            let (sck, mosi, nss) = {
                let pins = self.pins.lock();
                (pins.sck.clone(), pins.mosi.clone(), pins.nss.clone())
            };
            let outputs: Vec<&crate::core::wire::Wire> = [&sck, &mosi, &nss]
                .into_iter()
                .filter_map(|port| port.as_ref().map(|p| &**p.wire()))
                .collect();
            let miso_sources = self.miso_sources.lock().clone();
            let own_miso = |sink: &dyn WireSink, line: u32| {
                line == pin::MISO_LINE
                    && sink
                        .as_any()
                        .and_then(|a| a.downcast_ref::<InputSink>())
                        .is_some_and(|input| core::ptr::eq(&*input.shared, self))
            };
            frame_peers(
                MasterNets {
                    outputs: &outputs,
                    miso_sources: &miso_sources,
                },
                &own_miso,
            )
        } else {
            None
        };
        let upstream: Weak<dyn SpiUpstream> = self.this.clone();
        let delivery = match &peers {
            Some(peers) => {
                for part in peers {
                    part.set_upstream(Some(Weak::clone(&upstream)));
                }
                DELIVERY_FRAMES
            }
            None => DELIVERY_EDGES,
        };
        // Before the delivery, which is what the lock-free question reads
        // first.
        self.listened.store(
            self.link != Link::Wired || peers.as_deref().is_none_or(frame_end_heard),
            Ordering::Relaxed,
        );
        self.delivery.store(delivery, Ordering::Relaxed);
    }

    /// Bring the peripheral up to date before an access (`stm32.spi`'s rule:
    /// a debug access advances nothing, and an access is applied where its
    /// maker stands).
    fn sync(&self, attrs: MemAttrs) {
        let handle = self.lazy.lock().clone();
        let Some(handle) = handle else {
            return;
        };
        if attrs.debug {
            let _ = handle.sync(AccessKind::Debug);
            return;
        }
        if self.advancing.load(Ordering::Relaxed) {
            return;
        }
        let _ = handle.sync(AccessKind::Guest);
        if let Some(at) = handle.writer_tick(attrs.requester.0) {
            self.advance_to(at);
        }
    }

    /// Catch up before an input that is not a register moves.
    fn catch_up_now(&self) {
        if self.advancing.load(Ordering::Relaxed) {
            return;
        }
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    /// Start whatever can start at the tick the peripheral stands on: the
    /// write path's way of beginning a frame at the instant of the write.
    fn kick(&self) {
        let now = self.state.lock().ticks;
        self.advance_to(now);
    }

    fn drive_nss(&self, active: bool) {
        let active_high = self.state.lock().cfg2 & CFG2_SSIOP != 0;
        let pin = self.pins.lock().nss.clone();
        if let Some(pin) = pin {
            pin.set(Level::from_bool(active == active_high));
        }
        if self.link == Link::Transactional
            && let Some(bus) = &self.bus
        {
            bus.select(active.then_some(self.cs));
        }
    }

    fn emit(&self, out: Out, ports: &mut EdgePorts) {
        match out {
            Out::Sck(level) | Out::Mosi(level) => {
                let (sck, mosi) = ports.0.get_or_insert_with(|| {
                    let pins = self.pins.lock();
                    (pins.sck.clone(), pins.mosi.clone())
                });
                let pin = if matches!(out, Out::Sck(_)) {
                    sck
                } else {
                    mosi
                };
                if let Some(pin) = pin {
                    pin.set(level);
                }
            }
            Out::Nss(active) => self.drive_nss(active),
            Out::NssPulse => {
                self.drive_nss(false);
                self.drive_nss(true);
            }
        }
    }

    fn emit_all(&self, outs: &[Out]) {
        self.emit_with(outs, &mut EdgePorts::default());
    }

    fn emit_with(&self, outs: &[Out], ports: &mut EdgePorts) {
        for &out in outs {
            self.emit(out, ports);
        }
    }

    /// Drive `irq`, `dma-rx` and `dma-tx` where they moved, or all three,
    /// and return the two request levels, `(rx, tx)`.
    fn publish_lines(&self, force: bool) -> (bool, bool) {
        let (irq, (rx, tx)) = {
            let state = self.state.lock();
            (state.irq(), state.dma())
        };
        if !force
            && self.irq_level.load(Ordering::Relaxed) == irq
            && self.rx_level.load(Ordering::Relaxed) == rx
            && self.tx_level.load(Ordering::Relaxed) == tx
        {
            // Nothing moved, so nothing is driven: skip the pin lock and the
            // three port copies every catch-up and status read would pay.
            return (rx, tx);
        }
        let (irq_pin, rx_pin, tx_pin) = {
            let pins = self.pins.lock();
            (pins.irq.clone(), pins.dma_rx.clone(), pins.dma_tx.clone())
        };
        for (level, cache, pin) in [
            (irq, &self.irq_level, irq_pin),
            (rx, &self.rx_level, rx_pin),
            (tx, &self.tx_level, tx_pin),
        ] {
            let was = cache.swap(level, Ordering::Relaxed);
            if (force || was != level)
                && let Some(pin) = pin
            {
                pin.set(Level::from_bool(level));
            }
        }
        (rx, tx)
    }

    /// Ask the controllers that serve this peripheral's requests on demand to
    /// serve the ones that are up (`st.dma`, `RequestPin::serve_on_demand`;
    /// through `st.dmamux`, `InputPin::serve_on_demand`).
    ///
    /// From [`Shared::advance_to`], once the levels are driven and while
    /// `advancing` still stands: a request is served at the instant the
    /// catch-up or the register access that raised it stands on, and the
    /// beat's own access to `TXDR`/`RXDR` lands there too ([`Shared::sync`]
    /// does not move the peripheral from inside its own catch-up). Nothing
    /// of ours is held.
    #[cfg(feature = "dev-stm32-dma")]
    fn serve_on_demand(&self, rx: bool, tx: bool) {
        let handles: Vec<OnDemand> = {
            let demand = self.demand.lock();
            let (rx_demand, tx_demand) = &*demand;
            let mut out = Vec::new();
            if rx {
                out.extend(rx_demand.iter().cloned());
            }
            if tx {
                out.extend(tx_demand.iter().cloned());
            }
            out
        };
        for handle in &handles {
            handle.serve();
        }
    }

    /// Ask every DMA request pin on `dma-rx` and `dma-tx` — a controller's,
    /// or a request router's in front of one — to serve this peripheral on
    /// demand, and keep the handles that come back. From the realize sweep,
    /// once the whole graph is built.
    ///
    /// What this peripheral promises by asking holds by construction: the
    /// lines are driven from [`Shared::publish_lines`] with no lock of ours
    /// held, the handles are called after it ([`Shared::advance_to`]), and an
    /// access to a data register made from inside that call lands where the
    /// peripheral stands.
    #[cfg(feature = "dev-stm32-dma")]
    fn claim_on_demand(&self) {
        use crate::dev::stm32::dma::RequestPin;
        let claim = |port: &Option<WireSource>| {
            let mut out = Vec::new();
            if let Some(port) = port {
                let id = port.id();
                port.wire().all_sinks(|sink, _| {
                    if let Some(pin) = sink.as_any().and_then(|a| a.downcast_ref::<RequestPin>())
                        && let Some(handle) = pin.serve_on_demand(id)
                    {
                        out.push(handle);
                    }
                    #[cfg(feature = "dev-stm32-dmamux")]
                    if let Some(pin) = sink
                        .as_any()
                        .and_then(|a| a.downcast_ref::<crate::dev::stm32::dmamux::InputPin>())
                        && let Some(handle) = pin.serve_on_demand(id)
                    {
                        out.push(handle);
                    }
                    true
                });
            }
            out
        };
        let (rx, tx) = {
            let pins = self.pins.lock();
            (pins.dma_rx.clone(), pins.dma_tx.clone())
        };
        let found = (claim(&rx), claim(&tx));
        *self.demand.lock() = found;
    }

    /// Re-drive every output from the state.
    fn announce_all(&self) {
        let (sck, active) = {
            let state = self.state.lock();
            (state.format().mode.idle_level(), state.nss_active)
        };
        if self.link == Link::Wired {
            self.emit_all(&[Out::Sck(sck)]);
        }
        let active_high = self.state.lock().cfg2 & CFG2_SSIOP != 0;
        let pin = self.pins.lock().nss.clone();
        if let Some(pin) = pin {
            pin.set(Level::from_bool(active == active_high));
        }
        self.publish_lines(true);
    }

    /// Start a frame if one can start now. Called with the lock held.
    fn begin(state: &mut State, link: Link, out: &mut Vec<Out>) -> bool {
        if !state.could_begin() {
            return false;
        }
        let mask = state.format().mask();
        let tx = if state.transmits() {
            state.tx_fifo.remove(0)
        } else {
            // `MASRX`: a receive-only master suspends rather than overrun
            // (§50.11.1), checked where the frame would otherwise begin.
            if state.cr1 & CR1_MASRX != 0 && state.rx_fifo.len() >= state.capacity() {
                state.flags |= SR_SUSP;
                return false;
            }
            u32::MAX
        };
        let gap = if state.first {
            if state.cfg2 & CFG2_SSOE != 0 {
                state.cfg2 & CFG2_MSSI_MASK
            } else {
                0
            }
        } else {
            (state.cfg2 >> CFG2_MIDI_SHIFT) & 0xf
        };
        state.tx = tx & mask;
        state.busy = true;
        state.started = state.ticks.saturating_add(u64::from(gap) * state.period());
        state.edges = 0;
        state.shift_in = 0;
        if link == Link::Wired {
            out.push(Out::Mosi(state.tx_bit(0)));
        }
        true
    }

    /// A frame finished with `received` on the data line.
    fn finish(state: &mut State, received: u32, out: &mut Vec<Out>) {
        let received = state.format().truncate(received);
        state.busy = false;
        state.first = false;
        if state.receives() {
            // §50.5.2: the new value does not overwrite the FIFO, and "all data
            // transmitted subsequently are lost" until `OVR` is cleared.
            if state.flags & SR_OVR != 0 || state.rx_fifo.len() >= state.capacity() {
                state.flags |= SR_OVR;
            } else {
                state.rx_fifo.push(received);
            }
        }
        if !state.endless {
            state.ctsize = state.ctsize.saturating_sub(1);
            if state.ctsize == 0 {
                let tser = state.tser();
                if tser != 0 {
                    // §50.4.11 *Transaction handling*: TSER reloads TSIZE.
                    state.ctsize = tser;
                    state.cr2 = tser;
                    state.flags |= SR_TSERF;
                } else {
                    state.flags |= SR_EOT;
                    state.cr1 &= !CR1_CSTART;
                    state.csusp = false;
                    if state.nss_active {
                        state.nss_active = false;
                        out.push(Out::Nss(false));
                    }
                    return;
                }
            }
        }
        if state.csusp {
            state.csusp = false;
            state.cr1 &= !CR1_CSTART;
            state.flags |= SR_SUSP;
            return;
        }
        if state.cfg2 & (CFG2_SSOE | CFG2_SSOM) == (CFG2_SSOE | CFG2_SSOM)
            && (state.cfg2 >> CFG2_MIDI_SHIFT) & 0xf > 1
            && state.nss_active
        {
            out.push(Out::NssPulse);
        }
    }

    fn advance_to(&self, target: u64) {
        let was = self.advancing.swap(true, Ordering::Relaxed);
        self.advance_inner(target);
        // Driven, and served, before `advancing` drops: a beat a request
        // buys here is an access from inside this catch-up, at the tick it
        // stands on ([`Shared::serve_on_demand`]).
        let (rx, tx) = self.publish_lines(false);
        #[cfg(feature = "dev-stm32-dma")]
        if rx || tx {
            self.serve_on_demand(rx, tx);
        }
        #[cfg(not(feature = "dev-stm32-dma"))]
        let _ = (rx, tx);
        if !was {
            self.advancing.store(false, Ordering::Relaxed);
        }
    }

    fn advance_inner(&self, target: u64) {
        if !self.gate.live() {
            // No kernel clock, no `SCK`: a frame in flight slides with the
            // domain and finishes as many ticks after the clock returns as it
            // had left ([`gate`](super::gate)).
            let mut state = self.state.lock();
            let delta = target.saturating_sub(state.ticks);
            state.started = state.started.saturating_add(delta);
            state.ticks = state.ticks.max(target);
            self.publish(&state);
            return;
        }
        // One buffer and one look-up of the edge pins for the whole
        // catch-up, which on a wired link delivering frames whole is every
        // edge of a frame (module docs, *Frame-level delivery on a wired
        // link*).
        let mut out = Vec::new();
        let mut ports = EdgePorts::default();
        loop {
            enum Step {
                Done,
                Emit,
                Word(u32),
            }
            out.clear();
            let step = {
                let mut state = self.state.lock();
                if !state.busy {
                    if Shared::begin(&mut state, self.link, &mut out) {
                        self.publish(&state);
                        Step::Emit
                    } else {
                        state.ticks = state.ticks.max(target);
                        self.publish(&state);
                        Step::Done
                    }
                } else {
                    match self.link {
                        Link::Transactional => {
                            let end = state.end_tick();
                            if end > target {
                                state.ticks = state.ticks.max(target);
                                self.publish(&state);
                                Step::Done
                            } else {
                                state.ticks = state.ticks.max(end);
                                Step::Word(state.tx)
                            }
                        }
                        Link::Wired => {
                            let half = state.half();
                            let edge_at = state
                                .started
                                .saturating_add((u64::from(state.edges) + 1) * half);
                            if edge_at > target {
                                state.ticks = state.ticks.max(target);
                                self.publish(&state);
                                Step::Done
                            } else {
                                state.ticks = state.ticks.max(edge_at);
                                let k = state.edges;
                                let format = state.format();
                                let bits = u32::from(format.bits);
                                let idle = format.mode.idle_level();
                                let level = if k.is_multiple_of(2) {
                                    idle.inverted()
                                } else {
                                    idle
                                };
                                if format.mode.samples_on(level) {
                                    let bit = k / 2;
                                    if self.miso.load(Ordering::Relaxed) {
                                        state.shift_in |= match format.order {
                                            BitOrder::MsbFirst => 1 << (bits - 1 - bit),
                                            BitOrder::LsbFirst => 1 << bit,
                                        };
                                    }
                                } else {
                                    let next = k.div_ceil(2).min(bits - 1);
                                    out.push(Out::Mosi(state.tx_bit(next)));
                                }
                                out.push(Out::Sck(level));
                                state.edges += 1;
                                if state.edges >= 2 * bits {
                                    let received = state.shift_in;
                                    Shared::finish(&mut state, received, &mut out);
                                }
                                self.publish(&state);
                                Step::Emit
                            }
                        }
                    }
                }
            };
            match step {
                Step::Done => return,
                Step::Emit => self.emit_with(&out, &mut ports),
                Step::Word(word) => {
                    // Outward, with no lock of ours held.
                    let reply = self.bus.as_ref().map_or(u32::MAX, |bus| bus.transfer(word));
                    {
                        let mut state = self.state.lock();
                        Shared::finish(&mut state, reply, &mut out);
                        self.publish(&state);
                    }
                    self.emit_with(&out, &mut ports);
                }
            }
        }
    }

    /// `SPE` falling (§50.11.1): the FIFOs flush, the frame in flight is
    /// abandoned, `CSTART`/`IOLOCK` clear, and so do `OVR`, `UDR` and `CRCE`.
    fn disable(state: &mut State, out: &mut Vec<Out>) {
        state.tx_fifo.clear();
        state.rx_fifo.clear();
        state.busy = false;
        state.edges = 0;
        state.csusp = false;
        state.cr1 &= !(CR1_CSTART | CR1_IOLOCK | CR1_SPE);
        state.flags &= !(SR_OVR | SR_UDR | SR_CRCE);
        if state.nss_active {
            state.nss_active = false;
            out.push(Out::Nss(false));
        }
    }

    /// Take a mode fault if one is due: §50.5.2.
    fn check_mode_fault(state: &mut State, out: &mut Vec<Out>) {
        if state.mode_fault_due() {
            Shared::disable(state, out);
            state.flags |= SR_MODF;
            state.cfg2 &= !CFG2_MASTER;
        }
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    /// `RCC_xxRSTR` falling as well as rising: the block is deaf while the
    /// line stands, so the edges before it moves go by the state they had
    /// (`Gated::gate_edge`). The other edges are caught up below as well,
    /// which then finds nothing left to do.
    fn gate_edge(&self) {
        self.catch_up_now();
    }

    fn gate_enable(&self, high: bool) {
        self.catch_up_now();
        self.gate.set_enable(high);
    }

    fn gate_reset(&self) {
        self.catch_up_now();
        let release = {
            let mut state = self.state.lock();
            let ticks = state.ticks;
            let nss_in = state.nss_in;
            let release = state.nss_active;
            *state = State {
                ticks,
                nss_in,
                ..State::new(self.fifo, self.variant)
            };
            self.publish(&state);
            release
        };
        if release {
            self.drive_nss(false);
        }
        self.announce_all();
    }
}

// ---------------------------------------------------------------------------
// the register block
// ---------------------------------------------------------------------------

struct RegisterBlock {
    shared: Arc<Shared>,
}

impl fmt::Debug for RegisterBlock {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RegisterBlock").finish_non_exhaustive()
    }
}

impl RegisterBlock {
    /// One register's value. Side-effect free: the only register with a read
    /// side effect is `RXDR`, which is read through [`Self::read_rxdr`].
    fn read_register(&self, offset: u64) -> u32 {
        let state = self.shared.state.lock();
        let narrow = !state.wide();
        match offset {
            CR1 => state.cr1,
            CR2 => state.cr2,
            CFG1 => state.cfg1,
            CFG2 => state.cfg2,
            IER => state.ier,
            SR => state.sr(),
            CRCPOLY => state.crcpoly & if narrow { 0xffff } else { u32::MAX },
            UDRDR => state.udrdr & if narrow { 0xffff } else { u32::MAX },
            I2SCFGR if !state.u5 => state.i2scfgr,
            AUTOCR if state.u5 => state.autocr,
            // Write-only, or (the CRC) not computed: see the module docs.
            IFCR | TXDR | TXCRC | RXCRC => 0,
            _ => 0,
        }
    }

    /// Pop as many frames as an access of `len` bytes holds (§50.4.13). A
    /// debug read peeks.
    fn read_rxdr(&self, len: usize, debug: bool) -> [u8; 4] {
        let mut bytes = [0u8; 4];
        let mut state = self.shared.state.lock();
        if !state.enabled() {
            // "receive data register is read zero" (§50.11.1, `SPE`).
            return bytes;
        }
        let access = state.access_bytes();
        if len < access {
            // Narrower than a frame: forbidden, and it moves nothing.
            return bytes;
        }
        for i in 0..len / access {
            let frame = if debug {
                state.rx_fifo.get(i).copied().unwrap_or(0)
            } else if state.rx_fifo.is_empty() {
                0
            } else {
                state.rx_fifo.remove(0)
            };
            let le = frame.to_le_bytes();
            bytes[i * access..(i + 1) * access].copy_from_slice(&le[..access]);
        }
        if !debug {
            self.shared.publish(&state);
        }
        bytes
    }

    /// Push as many frames as `src` holds into the Tx FIFO.
    fn write_txdr(&self, src: &[u8]) {
        let mut state = self.shared.state.lock();
        if !state.enabled() || state.flags & SR_TXTF != 0 {
            return;
        }
        let access = state.access_bytes();
        if src.len() < access {
            return;
        }
        let mask = state.format().mask();
        for chunk in src.chunks_exact(access) {
            if state.tx_fifo.len() >= state.capacity()
                || (state.total != 0 && state.accepted >= state.total)
            {
                break;
            }
            let mut le = [0u8; 4];
            le[..access].copy_from_slice(chunk);
            state.tx_fifo.push(u32::from_le_bytes(le) & mask);
            state.accepted = state.accepted.saturating_add(1);
            if state.total != 0 && state.accepted >= state.total {
                // §50.11.6: TXTF "clears the TXIE and DXPIE masks".
                state.flags |= SR_TXTF;
                state.ier &= !(IER_TXPIE | IER_DXPIE);
            }
        }
        self.shared.publish(&state);
    }

    /// Write one register; returns the wire actions to perform afterwards.
    fn write_register(&self, offset: u64, value: u32) -> Vec<Out> {
        let mut out = Vec::new();
        let mut state = self.shared.state.lock();
        let enabled = state.enabled();
        let narrow = !state.wide();
        match offset {
            CR1 => {
                let mut want = value & CR1_SPE != 0;
                if want && state.flags & SR_MODF != 0 {
                    // "SPE is cleared and cannot be set when MODF error flag is
                    // active."
                    want = false;
                }
                let iolock = if enabled {
                    state.cr1 & CR1_IOLOCK
                } else if state.flags & SR_MODF == 0 {
                    value & CR1_IOLOCK
                } else {
                    0
                };
                let cstart = state.cr1 & CR1_CSTART;
                state.cr1 = (value & CR1_STORED) | iolock | cstart | if want { CR1_SPE } else { 0 };
                if enabled && !want {
                    Shared::disable(&mut state, &mut out);
                } else if !enabled && want {
                    state.ctsize = state.cr2 & 0xffff;
                    state.total = (state.cr2 & 0xffff) + state.tser();
                    state.accepted = 0;
                    state.first = true;
                    state.endless = state.ctsize == 0;
                }
                Shared::check_mode_fault(&mut state, &mut out);
                if state.enabled()
                    && state.master()
                    && value & CR1_CSTART != 0
                    && state.cr1 & CR1_CSTART == 0
                {
                    if state.ctsize == 0 && state.cr2 & 0xffff != 0 {
                        // A new session after `EOT` without a re-enable.
                        state.ctsize = state.cr2 & 0xffff;
                        state.total = state.ctsize + state.tser();
                        state.accepted = 0;
                    }
                    state.endless = state.ctsize == 0;
                    state.first = true;
                    state.cr1 |= CR1_CSTART;
                    if state.cfg2 & CFG2_SSOE != 0 && !state.nss_active {
                        state.nss_active = true;
                        out.push(Out::Nss(true));
                    }
                }
                if value & CR1_CSUSP != 0 && state.cr1 & CR1_CSTART != 0 {
                    if state.busy {
                        state.csusp = true;
                    } else {
                        state.cr1 &= !CR1_CSTART;
                        state.flags |= SR_SUSP;
                    }
                }
            }
            CR2 if state.u5 => {
                // RM0456 §68.8.2: `TSIZE` alone, and "when these bits are
                // changed by software, the SPI must be disabled".
                if !enabled {
                    state.cr2 = value & state.tsize_mask();
                    state.ctsize = state.cr2;
                }
            }
            CR2 => {
                let tser = value >> 16;
                if enabled {
                    // `TSIZE` is protected; `TSER` "can be set by software when
                    // its content is cleared only".
                    if state.cr2 >> 16 == 0 && tser != 0 {
                        state.cr2 = (state.cr2 & 0xffff) | (tser << 16);
                        state.total = state.total.saturating_add(tser);
                        state.flags &= !SR_TSERF;
                    }
                } else {
                    state.cr2 = value;
                    state.ctsize = value & 0xffff;
                    if tser != 0 {
                        state.flags &= !SR_TSERF;
                    }
                }
            }
            CFG1 => {
                let dma = CFG1_RXDMAEN | CFG1_TXDMAEN;
                if enabled {
                    state.cfg1 = (state.cfg1 & !dma) | (value & dma);
                } else {
                    let mut mask = if state.u5 { CFG1_MASK_U5 } else { CFG1_MASK };
                    if narrow {
                        mask &= !(0x10 | (0x10 << CFG1_CRCSIZE_SHIFT));
                    }
                    state.cfg1 = value & mask;
                    if state.limited() {
                        // RM0456 §68.8.3: on the limited instance `DSIZE[2:0]`
                        // and `CRCSIZE[2:0]` "are fixed to 1" and `FTHLV[3:2]`
                        // is reserved.
                        state.cfg1 = (state.cfg1 & !(0xc << CFG1_FTHLV_SHIFT))
                            | 0x7
                            | (0x7 << CFG1_CRCSIZE_SHIFT);
                    }
                }
            }
            CFG2 => {
                if !enabled && state.cr1 & CR1_IOLOCK == 0 {
                    state.cfg2 = value & if state.u5 { CFG2_MASK_U5 } else { CFG2_MASK };
                }
            }
            IER => state.ier = value & state.ier_mask(),
            IFCR => state.flags &= !(value & IFCR_MASK),
            CRCPOLY if !enabled => {
                state.crcpoly = value & if narrow { 0xffff } else { u32::MAX };
            }
            UDRDR if !enabled => {
                state.udrdr = value & if narrow { 0xffff } else { u32::MAX };
            }
            I2SCFGR if !enabled && !state.u5 => state.i2scfgr = value & I2SCFGR_MASK,
            AUTOCR if state.u5 => {
                let locked = if enabled { AUTOCR_SPE_LOCKED } else { 0 };
                state.autocr = (state.autocr & locked) | (value & AUTOCR_MASK & !locked);
            }
            _ => {}
        }
        self.shared.publish(&state);
        out
    }

    fn settle(&self, out: Vec<Out>) {
        self.shared.emit_all(&out);
        self.shared.kick();
        self.shared.publish_lines(false);
    }
}

/// Validate an access: 8, 16 or 32 bits, inside one word.
fn split(offset: u64, len: usize) -> Option<(u64, u64)> {
    if !matches!(len, 1 | 2 | 4) {
        return None;
    }
    let register = offset & !3;
    let within = offset - register;
    if within + len as u64 > 4 || !within.is_multiple_of(len as u64) {
        return None;
    }
    Some((register, within))
}

impl MemOps for RegisterBlock {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let (register, within) = split(offset, dst.len()).ok_or(BusError::BadAccess)?;
        if register > I2SCFGR || !self.shared.gate.live() {
            dst.fill(0);
            return Ok(());
        }
        self.shared.sync(attrs);
        if register == RXDR {
            let bytes = self.read_rxdr(dst.len(), attrs.debug);
            dst.copy_from_slice(&bytes[..dst.len()]);
            if !attrs.debug {
                self.shared.kick();
                self.shared.publish_lines(false);
            }
            return Ok(());
        }
        let bytes = self.read_register(register).to_le_bytes();
        let at = within as usize;
        dst.copy_from_slice(&bytes[at..at + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let (register, within) = split(offset, src.len()).ok_or(BusError::BadAccess)?;
        if attrs.debug {
            // A debug write would start a frame or move a chip select.
            return Err(BusError::BadAccess);
        }
        if register > I2SCFGR || !self.shared.gate.live() {
            return Ok(());
        }
        self.shared.sync(attrs);
        if register == TXDR {
            self.write_txdr(src);
            self.settle(Vec::new());
            return Ok(());
        }
        let value = if src.len() == 4 {
            u32::from_le_bytes([src[0], src[1], src[2], src[3]])
        } else {
            // A narrow store reaches its own lanes; `IFCR` and the strobes
            // read zero, so the rest of the word writes nothing.
            let mut bytes = self.read_register(register).to_le_bytes();
            let at = within as usize;
            bytes[at..at + src.len()].copy_from_slice(src);
            u32::from_le_bytes(bytes)
        };
        let out = self.write_register(register, value);
        self.settle(out);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::ANY
            .with_widths(Width::U8, Width::U32)
            .with_endian(Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// the input pins
// ---------------------------------------------------------------------------

struct InputSink {
    shared: Arc<Shared>,
    line: u32,
}

impl fmt::Debug for InputSink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("InputSink")
            .field("line", &self.line)
            .finish_non_exhaustive()
    }
}

impl WireSink for InputSink {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        if self.line == pin::MISO_LINE {
            self.shared.miso.store(level.as_bool(), Ordering::Relaxed);
            return;
        }
        self.shared.catch_up_now();
        let out = {
            let mut state = self.shared.state.lock();
            state.nss_in = level;
            let mut out = Vec::new();
            if self.shared.gate.live() {
                Shared::check_mode_fault(&mut state, &mut out);
            }
            self.shared.publish(&state);
            out
        };
        self.shared.emit_all(&out);
        self.shared.publish_lines(false);
    }

    fn as_any(&self) -> Option<&dyn core::any::Any> {
        Some(self)
    }
}

impl SpiUpstream for Shared {
    fn catch_up(&self) {
        self.catch_up_now();
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Stm32SpiH7 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `map` places the region and `wire` the pins.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let release = {
            let mut state = self.shared.state.lock();
            let ticks = state.ticks;
            let nss_in = state.nss_in;
            let release = state.nss_active;
            *state = State {
                ticks,
                nss_in,
                ..State::new(self.shared.fifo, self.shared.variant)
            };
            self.shared.publish(&state);
            release
        };
        self.shared.miso.store(true, Ordering::Relaxed);
        if release {
            self.shared.drive_nss(false);
        }
        self.shared.announce_all();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock().clone();
        w.write_u64(state.ticks)?;
        for word in [
            state.cr1,
            state.cr2,
            state.cfg1,
            state.cfg2,
            state.ier,
            state.flags,
            state.crcpoly,
            state.udrdr,
            // A U5 has no I2SCFGR and an H7 no AUTOCR: one slot serves both.
            if state.u5 {
                state.autocr
            } else {
                state.i2scfgr
            },
        ] {
            w.write_u32(word)?;
        }
        for fifo in [&state.tx_fifo, &state.rx_fifo] {
            w.write_u8(fifo.len() as u8)?;
            for &frame in fifo {
                w.write_u32(frame)?;
            }
        }
        w.write_u32(state.ctsize)?;
        w.write_u32(state.total)?;
        w.write_u32(state.accepted)?;
        w.write_bool(state.endless)?;
        w.write_bool(state.first)?;
        w.write_bool(state.csusp)?;
        w.write_bool(state.busy)?;
        w.write_u32(state.tx)?;
        w.write_u64(state.started)?;
        w.write_u32(state.edges)?;
        w.write_u32(state.shift_in)?;
        w.write_bool(state.nss_active)
        // `nss_in` and the MISO level belong to whoever drives them, and that
        // device restores and re-drives them (`ROADMAP.md` §4.5).
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::new(self.shared.fifo, self.shared.variant);
        state.ticks = r.read_u64()?;
        state.cr1 = r.read_u32()?;
        state.cr2 = r.read_u32()?;
        state.cfg1 = r.read_u32()?;
        state.cfg2 = r.read_u32()?;
        state.ier = r.read_u32()?;
        state.flags = r.read_u32()?;
        state.crcpoly = r.read_u32()?;
        state.udrdr = r.read_u32()?;
        if state.u5 {
            state.autocr = r.read_u32()? & AUTOCR_MASK;
        } else {
            state.i2scfgr = r.read_u32()?;
        }
        for rx in [false, true] {
            let len = usize::from(r.read_u8()?).min(usize::from(self.shared.fifo));
            let mut fifo = Vec::with_capacity(len);
            for _ in 0..len {
                fifo.push(r.read_u32()?);
            }
            if rx {
                state.rx_fifo = fifo;
            } else {
                state.tx_fifo = fifo;
            }
        }
        state.ctsize = r.read_u32()?;
        state.total = r.read_u32()?;
        state.accepted = r.read_u32()?;
        state.endless = r.read_bool()?;
        state.first = r.read_bool()?;
        state.csusp = r.read_bool()?;
        state.busy = r.read_bool()?;
        state.tx = r.read_u32()?;
        state.started = r.read_u64()?;
        state.edges = r.read_u32()?;
        state.shift_in = r.read_u32()?;
        state.nss_active = r.read_bool()?;
        let active = state.nss_active;
        let (irq, (rx, tx)) = (state.irq(), state.dma());
        {
            let mut slot = self.shared.state.lock();
            state.nss_in = slot.nss_in;
            *slot = state;
            self.shared.publish(&slot);
        }
        // The bus's chip select is no wire: put it back without telling the
        // part a select fell (`SpiBus::restore_select`). The wires are left to
        // the announce sweep after the load.
        if active
            && self.shared.link == Link::Transactional
            && let Some(bus) = &self.shared.bus
        {
            bus.restore_select(Some(self.shared.cs));
        }
        self.shared.irq_level.store(irq, Ordering::Relaxed);
        self.shared.rx_level.store(rx, Ordering::Relaxed);
        self.shared.tx_level.store(tx, Ordering::Relaxed);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = gate::sink(&self.shared, port, sources) {
            return Some(pin);
        }
        let line = match port {
            pin::MISO => pin::MISO_LINE,
            pin::NSS_IN => pin::NSS_IN_LINE,
            _ => return None,
        };
        if line == pin::MISO_LINE {
            self.shared.miso_sources.lock().extend_from_slice(sources);
            self.shared
                .delivery
                .store(DELIVERY_UNKNOWN, Ordering::Relaxed);
        }
        let sink = Arc::new(InputSink {
            shared: Arc::clone(&self.shared),
            line,
        });
        self.sinks.lock().push(Arc::clone(&sink));
        Some(SinkPin {
            sink: sink as Arc<dyn WireSink>,
            line,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        {
            let mut pins = self.shared.pins.lock();
            let slot = match port {
                pin::SCK => &mut pins.sck,
                pin::MOSI => &mut pins.mosi,
                pin::NSS => &mut pins.nss,
                pin::IRQ => &mut pins.irq,
                pin::DMA_RX => &mut pins.dma_rx,
                pin::DMA_TX => &mut pins.dma_tx,
                _ => {
                    return Err(Error::Config {
                        at: String::from(port),
                        message: alloc::format!(
                            "an STM32H7 SPI drives `{}`, `{}`, `{}`, `{}`, `{}` and `{}`",
                            pin::SCK,
                            pin::MOSI,
                            pin::NSS,
                            pin::IRQ,
                            pin::DMA_RX,
                            pin::DMA_TX
                        ),
                    });
                }
            };
            *slot = Some(source);
        }
        if matches!(port, pin::SCK | pin::MOSI | pin::NSS) {
            // A new net: what can see an edge is a question to ask again.
            self.shared
                .delivery
                .store(DELIVERY_UNKNOWN, Ordering::Relaxed);
        }
        self.shared.announce_all();
        Ok(())
    }

    fn announce(&self, port: &str) {
        // The realize sweep runs once the whole graph is built, so whatever
        // was decided from a part of it is decided again — now, and not at
        // the next catch-up: the scheduler reads the event before that, and
        // a board restored from a snapshot must be asked the same question
        // the saved one was.
        self.shared.redecide();
        // It is also when the controllers behind the request lines can be
        // found.
        #[cfg(feature = "dev-stm32-dma")]
        if port == pin::DMA_RX || port == pin::DMA_TX {
            self.shared.claim_on_demand();
        }
        #[cfg(not(feature = "dev-stm32-dma"))]
        let _ = port;
        self.shared.announce_all();
    }

    fn is_lazy(&self) -> bool {
        true
    }

    /// Yes: the three promises hold. Short of its next event a catch-up
    /// moves only the block's own tick — but for a frame's edges on a link
    /// delivering frames whole, which may fall due unwatched by definition
    /// (module docs, *Frame-level delivery on a wired link*) and which every
    /// part's own pins catch up before they act — and, where every part says
    /// nothing but this block sees it, the frame's end and what it does to
    /// the part, which only a catch-up can show
    /// (`SpiSlave::seen_only_through_master`). Catch-ups compose: an edge
    /// or a frame end lands on its tick however the walk is cut. And the
    /// event moves only through a register access or an input pin, both of
    /// which catch the block up through its handle first, a crowded round
    /// (which the scheduler marks), or a new delivery decision
    /// (`Shared::redecide`, which says so). An idle SPI is then no longer
    /// caught up at every round's close: a board has six (#219).
    fn quiet_between_events(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        Stm32SpiH7::advance_to(self, tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.shared.scheduled_event() {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    /// The frame's end where that is no event: the FIFOs, the packet flags
    /// and `CTSIZE` move there, so `SR` is steady only until then (module
    /// docs, *A frame nobody hears is no event*).
    fn next_read_change_tick(&self) -> Option<u64> {
        match self.shared.read_change() {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that an access can be placed where its maker stands
        // (`Shared::sync`).
        handle.read_at_readers();
        // So that a frame is one event only on a round nothing else takes
        // turns in (`Shared::scheduled_event`).
        handle.mirror_crowded(Arc::clone(&self.shared.crowded));
        *self.shared.lazy.lock() = Some(handle);
    }
}

impl Instance for Stm32SpiH7 {}

/// The `stm32.spi-h7` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32H7 SPI (RM0433 §50), or the U5's by `variant` (RM0456 §68), as a master: \
              CR1/CR2/CFG1/CFG2, 8- or 16-byte \
              FIFOs with packed TXDR/RXDR access, 4-to-32-bit frames, FTHLV packets and \
              TXP/RXP/DXP, TSIZE/TSER with EOT/TXTF/TSERF, CSTART/CSUSP/MASRX, hardware \
              NSS with SSOM/MIDI/MSSI, the mode fault, and the DMA request outputs",
    properties: &[
        PropertySpec {
            name: "link",
            kind: ValueKind::Str,
            required: true,
            summary: "how frames reach the slaves: `transactional` or `wired`",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named SPI bus this peripheral masters, for `transactional`",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "which chip select on that bus the NSS output stands for (default 0)",
        },
        PropertySpec {
            name: "fifo",
            kind: ValueKind::Uint,
            required: false,
            summary: "FIFO bytes: 16 for SPI1-3 (32-bit frames), 8 for SPI4-6 (16-bit). Default 16",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "`h7` (default, RM0433 §50) or `u5` (RM0456 §68: no TSER, BPASS, AUTOCR, \
                      no I2S; `fifo = 8` is the limited SPI3)",
        },
    ],
    construct: |props| Ok(Box::new(Stm32SpiH7::new(props)?)),
};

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Stm32SpiH7::new(props)?)))
}

/// What the validator should know about `stm32.spi-h7`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(
            PropSchema::new("link", ValueKind::Str)
                .required()
                .values(Link::NAMES),
        )
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .prop(PropSchema::new("fifo", ValueKind::Uint).range(8, 16))
        .prop(PropSchema::new("variant", ValueKind::Str).values(Variant::NAMES))
        .port(pin::SCK, PortDir::Out)
        .port(pin::MOSI, PortDir::Out)
        .port(pin::NSS, PortDir::Out)
        .port(pin::MISO, PortDir::In)
        .port(pin::NSS_IN, PortDir::In)
        .port(pin::IRQ, PortDir::Out)
        .port(pin::DMA_RX, PortDir::Out)
        .port(pin::DMA_TX, PortDir::Out)
        .region("")
        .region("regs");
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
