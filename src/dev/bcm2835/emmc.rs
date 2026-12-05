//! The BCM2835 EMMC controller: Arasan's SD host, an SD Host Controller
//! Standard Specification 3.0 design, driving a `sd.card` through a socket.
//!
//! # Register map
//!
//! At bus address `0x7e300000`, a `0x100`-byte window of 32-bit registers —
//! Peripherals chapter 5 is explicit that, "contrary to Arasan's
//! documentation", nothing narrower is accepted. The names are Broadcom's;
//! the layout is the standard SDHCI one, which is how the fields line up
//! (`CMDTM` is the SDHCI transfer mode in its low half and the command in its
//! high half, `CONTROL1` the clock control, timeout control and software
//! reset, and so on).
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x00` | `ARG2` | the argument of an automatic `CMD23` |
//! | `0x04` | `BLKSIZECNT` | `BLKSIZE` (bits 9:0, at most the 1 KiB FIFO) and `BLKCNT`, which counts down as blocks move when `TM_BLKCNT_EN` is set |
//! | `0x08` | `ARG1` | the argument |
//! | `0x0c` | `CMDTM` | writing it issues the command |
//! | `0x10`–`0x1c` | `RESP0`–`RESP3` | the response |
//! | `0x20` | `DATA` | the data port, one 32-bit word per access |
//! | `0x24` | `STATUS` | computed: inhibits, transfer directions, card detect, line levels |
//! | `0x28` | `CONTROL0` | stored: bus width, high speed, power, block-gap control |
//! | `0x2c` | `CONTROL1` | the clock (`CLK_STABLE` follows `CLK_INTLEN`), the data timeout, and the three self-clearing resets |
//! | `0x30` | `INTERRUPT` | the flags; write 1 to clear; `ERR` is computed |
//! | `0x34` | `IRPT_MASK` | a flag is only latched while its bit here is set |
//! | `0x38` | `IRPT_EN` | a latched flag interrupts while its bit here is set |
//! | `0x3c` | `CONTROL2` | the automatic-command error bits (read-only) and `UHSMODE`/`TUNEON`/`TUNED` |
//! | `0x40`, `0x44` | capabilities | not in Broadcom's map; see below |
//! | `0x50` | `FORCE_IRPT` | a write raises the flags it names |
//! | `0x70`–`0x90` | `BOOT_TIMEOUT`, `DBG_SEL`, `EXRDFIFO_CFG`, `EXRDFIFO_EN`, `TUNE_STEP`, `TUNE_STEPS_STD`, `TUNE_STEPS_DDR` | stored |
//! | `0xf0` | `SPI_INT_SPT` | stored |
//! | `0xfc` | `SLOTISR_VER` | the specification version and the slot's interrupt |
//!
//! Any other offset is storage that reads back what was written, so a
//! driver's write-then-verify of a register nothing here interprets works.
//!
//! # The capability registers
//!
//! Broadcom's map skips `0x40`–`0x4c`, where an SDHCI keeps its capability
//! registers, and an SDHCI driver reads them. They report what chapter 5
//! says the controller has: a 1 KiB maximum block (the FIFO), 8-bit and
//! 4-bit buses (`HCTL_8BIT`, `HCTL_DWIDTH`), high speed (`HCTL_HS_EN`) and
//! 3.3 V signalling; no SDMA and no ADMA (the `CMDTM` DMA-enable bit and the
//! `CONTROL0` DMA-select field are reserved in Broadcom's text — the data
//! moves through `DATA` or a paced external DMA). The base-clock field is
//! zero, "obtain the clock another way": the card clock comes from the clock
//! manager's `clk_emmc`, which this register cannot know. These values are
//! read off the document's register descriptions, not a dump of a part.
//!
//! `SLOTISR_VER` reports specification version 3.00 (encoding 2), the
//! version chapter 5 says the controller complies with, and vendor version
//! zero, the document's reset value.
//!
//! # Commands and data
//!
//! A write to `CMDTM` sends `CMD_INDEX` with `ARG1` to the card in the socket
//! and latches the response: a 48-bit one's payload in `RESP0`, a 136-bit
//! one with its CRC byte stripped, `RESP0`–`RESP3` holding bits 127:8 — the
//! SDHCI layout. (Chapter 5's `RESP0` text says "CID\[31:0\]", which would
//! keep the CRC; the specification the controller follows strips it, and
//! this model follows the specification.) `CMD_DONE` is set; an R1b command
//! without data also sets `DATA_DONE`, its busy period having already ended.
//! No card, or a card that stays silent when `CMD_RSPNS_TYPE` expected a
//! response, is a command timeout, `CTO_ERR`. With `CMD_IXCHK_EN` an R1 whose
//! echoed index differs is `CBAD_ERR`.
//!
//! `CMD_ISDATA` opens a data phase of `BLKCNT` blocks (with
//! `TM_MULTI_BLOCK` and `TM_BLKCNT_EN`), one block, or blocks until a `CMD12`
//! (multiple without the count). A read stages a block from the card and
//! raises `READ_RDY`; a write raises `WRITE_RDY` and takes a block through
//! `DATA` before handing it to the card. After the last block `DATA_DONE` is
//! set and, with `TM_AUTO_CMD_EN = 01`, the controller sends its own `CMD12`;
//! with `10` it sends `CMD23` with `ARG2` ahead of the command. A card that
//! stops giving or taking data is `DTO_ERR`. A command of `CMD_TYPE` abort
//! ends any transfer in flight.
//!
//! `dreq` is the `dma_req` handshake of chapter 5 (the DMA controller's
//! peripheral 11): high while a read transfer has bytes the host has not
//! taken, or a write transfer has room, so a DMA channel paced on it moves
//! exactly the transfer's words through `DATA`.
//!
//! # Time
//!
//! **Zero**, the card model's choice ([`crate::dev::sd::card`]): a command
//! completes inside the write to `CMDTM` and a block is staged by the time
//! `READ_RDY` is visible. The card clock is not modelled: `CLK_STABLE` reads
//! set as soon as `CLK_INTLEN` does (chapter 5 notes the bit only means a
//! clock edge was seen), the divider is stored, and tuning (`TUNEON`)
//! completes at once with `TUNED` set.
//!
//! # Debug reads
//!
//! Reading `DATA` with `MemAttrs::debug` returns the next word without
//! consuming it; nothing else has a read side effect.
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals*, chapter 5 (the EMMC introduction,
//! its notes on Arasan's IP, and every register description), and the GPU
//! interrupt it raises, 62, from the public errata list; the SD
//! Association's *SD Host Controller Simplified Specification* for the
//! standard SDHCI semantics chapter 5 defers to (the response layout, the
//! capability fields, the reset and auto-command behaviour); the *Physical
//! Layer Simplified Specification* for what the card answers. No driver,
//! firmware or emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireSource};
use crate::dev::sd::card::{Data, Reply, SdCard};
use crate::dev::sd::slots::{self, Slot};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.emmc";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x100;

/// The interrupt output (GPU IRQ 62).
pub const IRQ_PIN: &str = "irq";
/// The DMA request (DREQ 11).
pub const DREQ_PIN: &str = "dreq";

/// The register lock's place in the SD ladder (`dev::sd`'s `SLOT_RANK`):
/// below the socket, which is looked up first, and above the card's own
/// state, which a command reaches with the registers held.
const REGS_RANK: LockRank = LockRank::new(0x4d00);

// -- registers -----------------------------------------------------------------

const ARG2: u64 = 0x00;
const BLKSIZECNT: u64 = 0x04;
const ARG1: u64 = 0x08;
const CMDTM: u64 = 0x0c;
const RESP0: u64 = 0x10;
const RESP3: u64 = 0x1c;
const DATA: u64 = 0x20;
const STATUS: u64 = 0x24;
const CONTROL0: u64 = 0x28;
const CONTROL1: u64 = 0x2c;
const INTERRUPT: u64 = 0x30;
const IRPT_MASK: u64 = 0x34;
const IRPT_EN: u64 = 0x38;
const CONTROL2: u64 = 0x3c;
const CAPABILITIES0: u64 = 0x40;
const CAPABILITIES1: u64 = 0x44;
const FORCE_IRPT: u64 = 0x50;
const SLOTISR_VER: u64 = 0xfc;

// -- CMDTM -----------------------------------------------------------------------

const TM_BLKCNT_EN: u32 = 1 << 1;
const TM_AUTO_SHIFT: u32 = 2;
const TM_DAT_DIR: u32 = 1 << 4;
const TM_MULTI_BLOCK: u32 = 1 << 5;
const CMD_RSPNS_SHIFT: u32 = 16;
const CMD_IXCHK_EN: u32 = 1 << 20;
const CMD_ISDATA: u32 = 1 << 21;
const CMD_TYPE_SHIFT: u32 = 22;
const CMD_INDEX_SHIFT: u32 = 24;
/// The bits that exist: the DMA enable (bit 0) is reserved on this part.
const CMDTM_MASK: u32 = 0x3ffb_003e;

// -- CONTROL0 / CONTROL1 / CONTROL2 ----------------------------------------------

/// The `CONTROL0` bits a write stores: the bus width and speed, the power
/// and block-gap controls, boot and SPI modes. The DMA select (bits 4:3) is
/// reserved here.
const CONTROL0_MASK: u32 = 0x007f_0f27;
const C1_CLK_INTLEN: u32 = 1 << 0;
const C1_CLK_STABLE: u32 = 1 << 1;
const C1_SRST_HC: u32 = 1 << 24;
const C1_SRST_CMD: u32 = 1 << 25;
const C1_SRST_DATA: u32 = 1 << 26;
/// The `CONTROL1` bits a write stores: clock enable, generator mode and
/// divider, and the data timeout. The resets self-clear and `CLK_STABLE` is
/// computed.
const CONTROL1_MASK: u32 = 0x000f_ffe5;
const C2_TUNEON: u32 = 1 << 22;
const C2_TUNED: u32 = 1 << 23;
/// The `CONTROL2` bits a write stores: `UHSMODE` and `TUNED`.
const CONTROL2_MASK: u32 = 0x0087_0000;
/// The automatic-command errors in `CONTROL2`'s low half.
const C2_ACTO_ERR: u32 = 1 << 1;

// -- INTERRUPT --------------------------------------------------------------------

const INT_CMD_DONE: u32 = 1 << 0;
const INT_DATA_DONE: u32 = 1 << 1;
const INT_WRITE_RDY: u32 = 1 << 4;
const INT_READ_RDY: u32 = 1 << 5;
const INT_ERR: u32 = 1 << 15;
const INT_CTO_ERR: u32 = 1 << 16;
const INT_CBAD_ERR: u32 = 1 << 19;
const INT_DTO_ERR: u32 = 1 << 20;
const INT_ACMD_ERR: u32 = 1 << 24;
/// Every flag that exists: the doc's list for `INTERRUPT`.
const INT_FLAGS: u32 = 0x017f_7137;
const INT_ERRORS: u32 = 0xffff_0000;

// -- STATUS -----------------------------------------------------------------------

const ST_DAT_INHIBIT: u32 = 1 << 1;
const ST_DAT_ACTIVE: u32 = 1 << 2;
const ST_WRITE_TRANSFER: u32 = 1 << 8;
const ST_READ_TRANSFER: u32 = 1 << 9;
/// SDHCI's buffer write enable and buffer read enable, which Broadcom's map
/// leaves reserved; set alongside the document's own two bits.
const ST_BUF_WRITE: u32 = 1 << 10;
const ST_BUF_READ: u32 = 1 << 11;
/// SDHCI: card inserted, card state stable, card-detect pin level.
const ST_CARD: u32 = 0x7 << 16;
/// SDHCI: the write-protect pin reads "writable".
const ST_WP: u32 = 1 << 19;
/// The line levels at rest: DAT3–0, CMD, DAT7–4 all high (the document's
/// reset values).
const ST_LEVELS: u32 = (0xf << 20) | (1 << 24) | (0xf << 25);

/// Capabilities, low word: 1 KiB blocks (17:16 = 1), 8-bit bus (18), high
/// speed (21), 3.3 V (24). See the module docs.
const CAPS0: u32 = (1 << 16) | (1 << 18) | (1 << 21) | (1 << 24);
/// `SLOTISR_VER`'s fixed half: specification version 3.00.
const SDVERSION: u32 = 2 << 16;

/// Which way a data phase moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Dir {
    Read,
    Write,
}

/// A data phase in flight.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Transfer {
    dir: Dir,
    /// The current block: staged from the card (read), or filling (write).
    buf: Vec<u8>,
    /// Read: the next byte to hand out.
    pos: usize,
    /// Blocks after the current one; `None` runs until a `CMD12`.
    left: Option<u32>,
    /// Send `CMD12` after the last block.
    auto_stop: bool,
    /// The block length.
    block: usize,
    /// `BLKCNT` counts down.
    counted: bool,
}

impl Transfer {
    /// Whether the host has something to do: bytes to take, or room to give.
    fn wants_service(&self) -> bool {
        match self.dir {
            Dir::Read => self.pos < self.buf.len(),
            Dir::Write => self.buf.len() < self.block,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    arg2: u32,
    blksizecnt: u32,
    arg1: u32,
    cmdtm: u32,
    resp: [u32; 4],
    control0: u32,
    control1: u32,
    interrupt: u32,
    irpt_mask: u32,
    irpt_en: u32,
    control2: u32,
    /// Registers stored without interpretation, by offset.
    other: BTreeMap<u8, u32>,
    xfer: Option<Transfer>,
}

impl State {
    fn new() -> State {
        State {
            arg2: 0,
            blksizecnt: 0,
            arg1: 0,
            cmdtm: 0,
            resp: [0; 4],
            control0: 0,
            control1: 0,
            interrupt: 0,
            irpt_mask: 0,
            irpt_en: 0,
            control2: 0,
            other: BTreeMap::new(),
            xfer: None,
        }
    }

    /// Latch `flags`, those `IRPT_MASK` lets through.
    fn raise(&mut self, flags: u32) {
        self.interrupt |= flags & self.irpt_mask & INT_FLAGS;
    }

    /// `INTERRUPT` as read: the flags plus the computed `ERR`.
    fn interrupt(&self) -> u32 {
        let err = self.interrupt & INT_ERRORS != 0;
        self.interrupt | (u32::from(err) * INT_ERR)
    }

    fn irq(&self) -> bool {
        self.interrupt() & self.irpt_en != 0
    }

    fn dreq(&self) -> bool {
        self.xfer.as_ref().is_some_and(Transfer::wants_service)
    }

    fn status(&self, card: bool) -> u32 {
        let mut v = ST_LEVELS | ST_WP;
        if card {
            v |= ST_CARD;
        }
        if let Some(t) = &self.xfer {
            v |= ST_DAT_INHIBIT | ST_DAT_ACTIVE;
            if t.wants_service() {
                v |= match t.dir {
                    Dir::Read => ST_READ_TRANSFER | ST_BUF_READ,
                    Dir::Write => ST_WRITE_TRANSFER | ST_BUF_WRITE,
                };
            }
        }
        v
    }
}

struct Registers {
    slot: Arc<Slot>,
    slot_name: String,
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    dreq: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Registers")
            .field("slot", &self.slot_name)
            .finish_non_exhaustive()
    }
}

/// The EMMC controller.
#[derive(Debug)]
pub struct Emmc {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Emmc {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind, or one this
    /// class does not know was given.
    pub fn new(props: &Props) -> Result<Emmc> {
        let mut r = props.reader();
        let slot_name = r.or("slot", String::from("sd0"))?;
        r.finish()?;
        Ok(Emmc::with_slot(
            slots::attach(props, &slot_name)?,
            slot_name,
        ))
    }

    /// Build one against a socket the caller already has.
    #[must_use]
    pub fn with_slot(slot: Arc<Slot>, slot_name: String) -> Emmc {
        let regs = Arc::new(Registers {
            slot,
            slot_name,
            state: Mutex::with_rank(REGS_RANK, State::new()),
            irq: Mutex::with_rank(LockRank::LEAF, None),
            dreq: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region: RegionRef = Arc::new(Region::io(
            "bcm2835.emmc",
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Emmc { regs, region }
    }

    /// Whether the interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.regs.state.lock().irq()
    }

    /// Whether the DMA request is asserted.
    #[must_use]
    pub fn dreq_asserted(&self) -> bool {
        self.regs.state.lock().dreq()
    }
}

impl Registers {
    /// Drive both outputs from the state. Called with no lock held.
    fn refresh(&self) {
        let (irq, dreq) = {
            let s = self.state.lock();
            (s.irq(), s.dreq())
        };
        for (pin, level) in [(&self.irq, irq), (&self.dreq, dreq)] {
            let out = pin.lock().clone();
            if let Some(out) = out {
                out.set(Level::from_bool(level));
            }
        }
    }

    /// Issue the command `CMDTM` names.
    fn issue(s: &mut State, card: Option<&Arc<SdCard>>, value: u32) {
        s.cmdtm = value & CMDTM_MASK;
        let index = ((value >> CMD_INDEX_SHIFT) & 0x3f) as u8;
        let rsp = (value >> CMD_RSPNS_SHIFT) & 3;
        let abort = (value >> CMD_TYPE_SHIFT) & 3 == 3;
        // A new data command, or an abort, ends any transfer in flight.
        if (abort || value & CMD_ISDATA != 0)
            && s.xfer.take().is_some()
            && let Some(card) = card
        {
            card.abort();
        }
        let Some(card) = card else {
            // Nobody on the CMD line.
            s.raise(if rsp == 0 { INT_CMD_DONE } else { INT_CTO_ERR });
            return;
        };
        let auto = (value >> TM_AUTO_SHIFT) & 3;
        if value & CMD_ISDATA != 0 && auto == 2 {
            // Auto CMD23: the block count goes first, with ARG2.
            if matches!(card.command(23, s.arg2), Reply::None) {
                s.control2 |= C2_ACTO_ERR;
                s.raise(INT_ACMD_ERR);
                return;
            }
        }
        match card.command(index, s.arg1) {
            Reply::None => {
                if rsp == 0 {
                    s.resp = [0; 4];
                    s.raise(INT_CMD_DONE);
                } else {
                    s.raise(INT_CTO_ERR);
                }
                return;
            }
            Reply::Short {
                index: echoed,
                value: v,
                ..
            } => {
                s.resp = [v, 0, 0, 0];
                if value & CMD_IXCHK_EN != 0 && echoed != 0x3f && echoed != index {
                    s.raise(INT_CBAD_ERR);
                }
            }
            Reply::Long(words) => {
                // Bits 127:8 of the response, the CRC byte stripped.
                let wide = (u128::from(words[0]) << 96)
                    | (u128::from(words[1]) << 64)
                    | (u128::from(words[2]) << 32)
                    | u128::from(words[3]);
                let shifted = wide >> 8;
                s.resp = [
                    shifted as u32,
                    (shifted >> 32) as u32,
                    (shifted >> 64) as u32,
                    (shifted >> 96) as u32,
                ];
            }
        }
        s.raise(INT_CMD_DONE);
        if value & CMD_ISDATA == 0 {
            if rsp == 3 {
                // R1b: the busy period is already over.
                s.raise(INT_DATA_DONE);
            }
            return;
        }
        let multi = value & TM_MULTI_BLOCK != 0;
        let counted = multi && value & TM_BLKCNT_EN != 0;
        let blocks = if counted { s.blksizecnt >> 16 } else { 1 };
        let block = (s.blksizecnt & 0x3ff) as usize;
        if blocks == 0 || block == 0 {
            s.raise(INT_DATA_DONE);
            return;
        }
        let mut t = Transfer {
            dir: if value & TM_DAT_DIR != 0 {
                Dir::Read
            } else {
                Dir::Write
            },
            buf: Vec::new(),
            pos: 0,
            left: if multi && !counted {
                None
            } else {
                Some(blocks - 1)
            },
            auto_stop: multi && auto == 1,
            block,
            counted,
        };
        match t.dir {
            Dir::Read => {
                if !Self::fill(card, &mut t) {
                    s.raise(INT_DTO_ERR);
                    return;
                }
                s.raise(INT_READ_RDY);
            }
            Dir::Write => s.raise(INT_WRITE_RDY),
        }
        s.xfer = Some(t);
    }

    /// Stage the next block of a read.
    fn fill(card: &SdCard, t: &mut Transfer) -> bool {
        t.buf.clear();
        t.buf.resize(t.block, 0);
        t.pos = 0;
        card.read_data(&mut t.buf) == Data::Moved
    }

    /// A whole block has moved through `DATA`: on to the next, or done.
    fn block_done(s: &mut State, card: Option<&Arc<SdCard>>) {
        let Some(mut t) = s.xfer.take() else {
            return;
        };
        if t.dir == Dir::Write && !card.is_some_and(|c| c.write_data(&t.buf) == Data::Moved) {
            s.raise(INT_DTO_ERR);
            return;
        }
        if t.counted {
            let count = (s.blksizecnt >> 16).saturating_sub(1);
            s.blksizecnt = (s.blksizecnt & 0xffff) | (count << 16);
        }
        let more = match t.left {
            Some(0) => false,
            Some(n) => {
                t.left = Some(n - 1);
                true
            }
            None => true,
        };
        if !more {
            if t.auto_stop
                && let Some(card) = card
            {
                // The controller's own CMD12. Its response goes where SDHCI
                // puts an automatic command's: the top response word.
                match card.command(12, 0) {
                    Reply::Short { value, .. } => s.resp[3] = value,
                    _ => {
                        s.control2 |= C2_ACTO_ERR;
                        s.raise(INT_ACMD_ERR);
                    }
                }
            }
            s.raise(INT_DATA_DONE);
            return;
        }
        match t.dir {
            Dir::Read => {
                let ok = card.is_some_and(|c| Self::fill(c, &mut t));
                if !ok {
                    s.raise(INT_DTO_ERR);
                    return;
                }
                s.raise(INT_READ_RDY);
            }
            Dir::Write => {
                t.buf.clear();
                s.raise(INT_WRITE_RDY);
            }
        }
        s.xfer = Some(t);
    }

    /// Read a word from `DATA`.
    fn read_data(s: &mut State, card: Option<&Arc<SdCard>>) -> u32 {
        let Some(t) = s.xfer.as_mut().filter(|t| t.dir == Dir::Read) else {
            return 0;
        };
        let mut v = 0u32;
        for i in 0..4 {
            if let Some(b) = t.buf.get(t.pos) {
                v |= u32::from(*b) << (8 * i);
                t.pos += 1;
            }
        }
        if t.pos >= t.buf.len() {
            Self::block_done(s, card);
        }
        v
    }

    /// Write a word to `DATA`.
    fn write_data(s: &mut State, card: Option<&Arc<SdCard>>, v: u32) {
        let Some(t) = s.xfer.as_mut().filter(|t| t.dir == Dir::Write) else {
            return;
        };
        for i in 0..4 {
            if t.buf.len() < t.block {
                t.buf.push((v >> (8 * i)) as u8);
            }
        }
        if t.buf.len() >= t.block {
            Self::block_done(s, card);
        }
    }

    fn read_reg(s: &State, card: bool, offset: u64) -> u32 {
        match offset {
            ARG2 => s.arg2,
            BLKSIZECNT => s.blksizecnt,
            ARG1 => s.arg1,
            CMDTM => s.cmdtm,
            RESP0..=RESP3 => s.resp[((offset - RESP0) / 4) as usize],
            DATA => 0,
            STATUS => s.status(card),
            CONTROL0 => s.control0,
            CONTROL1 => {
                let stable = s.control1 & C1_CLK_INTLEN != 0;
                s.control1 | (u32::from(stable) * C1_CLK_STABLE)
            }
            INTERRUPT => s.interrupt(),
            IRPT_MASK => s.irpt_mask,
            IRPT_EN => s.irpt_en,
            CONTROL2 => s.control2,
            CAPABILITIES0 => CAPS0,
            CAPABILITIES1 | FORCE_IRPT => 0,
            SLOTISR_VER => SDVERSION | u32::from(s.irq()),
            _ => s.other.get(&(offset as u8)).copied().unwrap_or(0),
        }
    }

    fn write_reg(s: &mut State, card: Option<&Arc<SdCard>>, offset: u64, v: u32) {
        match offset {
            ARG2 => s.arg2 = v,
            BLKSIZECNT => s.blksizecnt = v & 0xffff_03ff,
            ARG1 => s.arg1 = v,
            CMDTM => Self::issue(s, card, v),
            DATA => Self::write_data(s, card, v),
            CONTROL0 => s.control0 = v & CONTROL0_MASK,
            CONTROL1 => {
                if v & C1_SRST_HC != 0 {
                    // The whole host: every register to its reset value.
                    if s.xfer.is_some()
                        && let Some(card) = card
                    {
                        card.abort();
                    }
                    *s = State::new();
                    return;
                }
                if v & C1_SRST_DATA != 0 {
                    if s.xfer.take().is_some()
                        && let Some(card) = card
                    {
                        card.abort();
                    }
                    s.interrupt &= !(INT_DATA_DONE | INT_READ_RDY | INT_WRITE_RDY | (1 << 2));
                }
                if v & C1_SRST_CMD != 0 {
                    s.interrupt &= !INT_CMD_DONE;
                }
                s.control1 = v & CONTROL1_MASK;
            }
            INTERRUPT => s.interrupt &= !(v & INT_FLAGS),
            IRPT_MASK => {
                s.irpt_mask = v & INT_FLAGS;
                // A flag whose latch is turned off reads clear.
                s.interrupt &= s.irpt_mask;
            }
            IRPT_EN => s.irpt_en = v & INT_FLAGS,
            CONTROL2 => {
                let mut c2 = (s.control2 & 0xffff) | (v & CONTROL2_MASK);
                if v & C2_TUNEON != 0 {
                    // Tuning completes at once (see "Time").
                    c2 |= C2_TUNED;
                }
                s.control2 = c2;
            }
            FORCE_IRPT => s.interrupt |= v & INT_FLAGS,
            RESP0..=RESP3 | STATUS | CAPABILITIES0 | CAPABILITIES1 | SLOTISR_VER => {}
            _ => {
                s.other.insert(offset as u8, v);
            }
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        let offset = offset & !3;
        let card = self.slot.card();
        let v = {
            let mut s = self.state.lock();
            if offset == DATA {
                if attrs.debug {
                    // A debugger's look at the port pops nothing.
                    s.xfer
                        .as_ref()
                        .filter(|t| t.dir == Dir::Read)
                        .map_or(0, |t| {
                            (0..4).fold(0u32, |acc, i| {
                                acc | t.buf.get(t.pos + i).map_or(0, |b| u32::from(*b) << (8 * i))
                            })
                        })
                } else {
                    Self::read_data(&mut s, card.as_ref())
                }
            } else {
                Self::read_reg(&s, card.is_some(), offset)
            }
        };
        dst.copy_from_slice(&v.to_le_bytes());
        if offset == DATA && !attrs.debug {
            self.refresh();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || attrs.debug {
            return Err(BusError::BadAccess);
        }
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        let card = self.slot.card();
        Self::write_reg(&mut self.state.lock(), card.as_ref(), offset & !3, v);
        self.refresh();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// The `bcm2835.emmc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 EMMC: an Arasan SDHCI SD host, by PIO or a paced DMA, driving a sd.card",
    properties: &[PropertySpec {
        name: "slot",
        kind: ValueKind::Str,
        required: false,
        summary: "the card socket this controller drives, by name (default \"sd0\")",
    }],
    construct: |props| Ok(Box::new(Emmc::new(props)?)),
};

impl Device for Emmc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::new();
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let pin = match port {
            IRQ_PIN => &self.regs.irq,
            DREQ_PIN => &self.regs.dreq,
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: String::from("the EMMC drives `irq` and `dreq`"),
                });
            }
        };
        *pin.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock();
        for v in [
            s.arg2,
            s.blksizecnt,
            s.arg1,
            s.cmdtm,
            s.resp[0],
            s.resp[1],
            s.resp[2],
            s.resp[3],
            s.control0,
            s.control1,
            s.interrupt,
            s.irpt_mask,
            s.irpt_en,
            s.control2,
        ] {
            w.write_u32(v)?;
        }
        w.write_seq_len(s.other.len() as u64)?;
        for (k, v) in &s.other {
            w.write_u8(*k)?;
            w.write_u32(*v)?;
        }
        match &s.xfer {
            None => w.write_bool(false)?,
            Some(t) => {
                w.write_bool(true)?;
                w.write_bool(t.dir == Dir::Read)?;
                w.write_bytes(&t.buf)?;
                w.write_u32(t.pos as u32)?;
                w.write_bool(t.left.is_some())?;
                w.write_u32(t.left.unwrap_or(0))?;
                w.write_bool(t.auto_stop)?;
                w.write_u32(t.block as u32)?;
                w.write_bool(t.counted)?;
            }
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::new();
        s.arg2 = r.read_u32()?;
        s.blksizecnt = r.read_u32()? & 0xffff_03ff;
        s.arg1 = r.read_u32()?;
        s.cmdtm = r.read_u32()? & CMDTM_MASK;
        for word in &mut s.resp {
            *word = r.read_u32()?;
        }
        s.control0 = r.read_u32()? & CONTROL0_MASK;
        s.control1 = r.read_u32()? & CONTROL1_MASK;
        s.interrupt = r.read_u32()? & INT_FLAGS;
        s.irpt_mask = r.read_u32()? & INT_FLAGS;
        s.irpt_en = r.read_u32()? & INT_FLAGS;
        s.control2 = r.read_u32()?;
        let count = r.read_seq_len(5)?;
        for _ in 0..count {
            let k = r.read_u8()?;
            let v = r.read_u32()?;
            s.other.insert(k, v);
        }
        if r.read_bool()? {
            let dir = if r.read_bool()? {
                Dir::Read
            } else {
                Dir::Write
            };
            let buf = r.read_bytes()?.to_vec();
            let pos = r.read_u32()? as usize;
            let bounded = r.read_bool()?;
            let left = r.read_u32()?;
            let auto_stop = r.read_bool()?;
            let block = (r.read_u32()? & 0x3ff) as usize;
            let counted = r.read_bool()?;
            if buf.len() > block || pos > buf.len() {
                return Err(Error::State(String::from(
                    "an EMMC transfer whose buffer does not fit its block",
                )));
            }
            s.xfer = Some(Transfer {
                dir,
                buf,
                pos,
                left: bounded.then_some(left),
                auto_stop,
                block,
                counted,
            });
        }
        *self.regs.state.lock() = s;
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Emmc {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Emmc::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("slot", ValueKind::Str))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port(DREQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::sd::card::{BusMode, Identity, IdentityText};

    const BLOCK: usize = 512;

    fn card() -> Arc<SdCard> {
        let id = Identity::new(
            1024 * 1024,
            true,
            false,
            IdentityText {
                manufacturer: 0x03,
                oem: "RE",
                product: "RSEMU",
                revision: 0x10,
                serial: 1,
                year: 2024,
                month: 1,
            },
        )
        .unwrap();
        let card = Arc::new(SdCard::with_identity(id, BusMode::Sd, 1).unwrap());
        let mut image = alloc::vec![0u8; 4 * BLOCK];
        for (i, b) in image.iter_mut().enumerate() {
            *b = (i / BLOCK) as u8 ^ (i as u8);
        }
        card.load_image(0, &image).unwrap();
        card
    }

    fn host(with_card: bool) -> (Emmc, Arc<Slot>) {
        let slot = Arc::new(Slot::new());
        if with_card {
            slot.insert(card()).unwrap();
        }
        (
            Emmc::with_slot(Arc::clone(&slot), String::from("sd0")),
            slot,
        )
    }

    fn w(h: &Emmc, off: u64, v: u32) {
        h.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(h: &Emmc, off: u64) -> u32 {
        let mut b = [0u8; 4];
        h.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    /// The `CMDTM` value for `index` with response type `rsp`.
    const fn cmd(index: u32, rsp: u32) -> u32 {
        (index << CMD_INDEX_SHIFT) | (rsp << CMD_RSPNS_SHIFT)
    }

    /// Clear every flag, issue, and return `RESP0`.
    fn command(h: &Emmc, cmdtm: u32, arg: u32) -> u32 {
        w(h, INTERRUPT, u32::MAX);
        w(h, ARG1, arg);
        w(h, CMDTM, cmdtm);
        r(h, RESP0)
    }

    /// Reset, clock up, unmask every flag, and walk the identification
    /// sequence a driver does: CMD0, CMD8, ACMD41, CMD2, CMD3, CMD7.
    fn bring_up(h: &Emmc) {
        w(h, CONTROL1, C1_SRST_HC);
        assert_eq!(r(h, CONTROL1) & C1_SRST_HC, 0, "the reset self-clears");
        w(h, CONTROL1, C1_CLK_INTLEN | (1 << 2));
        assert_ne!(r(h, CONTROL1) & C1_CLK_STABLE, 0);
        w(h, IRPT_MASK, INT_FLAGS);
        command(h, cmd(0, 0), 0);
        assert_eq!(r(h, INTERRUPT) & INT_CMD_DONE, INT_CMD_DONE);
        assert_eq!(command(h, cmd(8, 2), 0x1aa) & 0xfff, 0x1aa);
        command(h, cmd(55, 2), 0);
        let ocr = command(h, cmd(41, 2), 0x40ff_8000);
        assert_ne!(ocr & (1 << 31), 0, "powered up");
        command(h, cmd(2, 1), 0);
        assert_eq!(r(h, INTERRUPT), INT_CMD_DONE);
        let r6 = command(h, cmd(3, 2), 0);
        command(h, cmd(7, 3), r6 & 0xffff_0000);
        assert_eq!(r(h, INTERRUPT), INT_CMD_DONE | INT_DATA_DONE, "R1b");
        w(h, BLKSIZECNT, BLOCK as u32);
    }

    fn expected(block: usize) -> Vec<u8> {
        (0..BLOCK)
            .map(|i| block as u8 ^ ((block * BLOCK + i) as u8))
            .collect()
    }

    fn read_block(h: &Emmc) -> Vec<u8> {
        (0..BLOCK / 4)
            .flat_map(|_| r(h, DATA).to_le_bytes())
            .collect()
    }

    #[test]
    fn identification_and_a_card_detect() {
        let (h, slot) = host(true);
        bring_up(&h);
        assert_ne!(r(&h, STATUS) & (1 << 16), 0, "card inserted");
        // Deselect, then CID with its CRC stripped: RESP3 bits 23:16 are
        // the manufacturer.
        command(&h, cmd(7, 0), 0);
        command(&h, cmd(10, 1), 0x0001_0000);
        assert_eq!(r(&h, INTERRUPT), INT_CMD_DONE);
        let cid = slot.card().unwrap().identity().cid;
        assert_eq!((r(&h, RESP0 + 12) >> 16) & 0xff, u32::from(cid[0]));
        assert_eq!(r(&h, SLOTISR_VER) >> 16 & 0xff, 2);
    }

    #[test]
    fn a_single_block_read_through_data() {
        let (h, _) = host(true);
        bring_up(&h);
        w(&h, IRPT_EN, INT_READ_RDY | INT_DATA_DONE);
        command(&h, cmd(17, 2) | CMD_ISDATA | TM_DAT_DIR, 1);
        assert_eq!(r(&h, INTERRUPT), INT_CMD_DONE | INT_READ_RDY);
        assert!(h.irq_asserted());
        assert!(h.dreq_asserted());
        assert_ne!(r(&h, STATUS) & ST_READ_TRANSFER, 0);
        // A debugger's look pops nothing.
        let mut peek = [0u8; 4];
        h.regs
            .read(DATA, &mut peek, MemAttrs::DEFAULT.with_debug(true))
            .unwrap();
        w(&h, INTERRUPT, INT_READ_RDY);
        assert_eq!(read_block(&h), expected(1));
        assert_eq!(&peek, &expected(1)[..4]);
        assert_eq!(r(&h, INTERRUPT), INT_CMD_DONE | INT_DATA_DONE);
        assert!(!h.dreq_asserted());
        assert_eq!(r(&h, STATUS) & ST_DAT_INHIBIT, 0);
    }

    #[test]
    fn a_counted_multi_block_read_ends_with_an_automatic_stop() {
        let (h, slot) = host(true);
        bring_up(&h);
        w(&h, BLKSIZECNT, (3 << 16) | BLOCK as u32);
        command(
            &h,
            cmd(18, 2)
                | CMD_ISDATA
                | TM_DAT_DIR
                | TM_MULTI_BLOCK
                | TM_BLKCNT_EN
                | (1 << TM_AUTO_SHIFT),
            0,
        );
        for b in 0..3 {
            assert_ne!(r(&h, INTERRUPT) & INT_READ_RDY, 0, "block {b} ready");
            w(&h, INTERRUPT, INT_READ_RDY);
            assert_eq!(read_block(&h), expected(b));
        }
        assert_eq!(r(&h, BLKSIZECNT) >> 16, 0, "BLKCNT counted down");
        assert_ne!(r(&h, INTERRUPT) & INT_DATA_DONE, 0);
        assert_eq!(r(&h, INTERRUPT) & INT_ERR, 0);
        // The automatic CMD12 put the card back in the transfer state.
        let status = slot.card().unwrap().peek_status();
        assert_eq!((status >> 9) & 0xf, 4);
    }

    #[test]
    fn a_write_reaches_the_card() {
        let (h, slot) = host(true);
        bring_up(&h);
        command(&h, cmd(24, 2) | CMD_ISDATA, 2);
        assert_ne!(r(&h, INTERRUPT) & INT_WRITE_RDY, 0);
        assert_ne!(r(&h, STATUS) & ST_WRITE_TRANSFER, 0);
        for i in 0..BLOCK / 4 {
            w(&h, DATA, 0xa5a5_0000 | i as u32);
        }
        assert_ne!(r(&h, INTERRUPT) & INT_DATA_DONE, 0);
        let mut got = [0u8; 8];
        slot.card()
            .unwrap()
            .read_media(2 * BLOCK as u64, &mut got)
            .unwrap();
        assert_eq!(got, [0, 0, 0xa5, 0xa5, 1, 0, 0xa5, 0xa5]);
    }

    #[test]
    fn an_empty_socket_times_out() {
        let (h, _) = host(false);
        w(&h, IRPT_MASK, INT_FLAGS);
        w(&h, IRPT_EN, INT_ERR | INT_CTO_ERR);
        command(&h, cmd(8, 2), 0x1aa);
        let int = r(&h, INTERRUPT);
        assert_ne!(int & INT_CTO_ERR, 0);
        assert_ne!(int & INT_ERR, 0);
        assert_eq!(int & INT_CMD_DONE, 0);
        assert!(h.irq_asserted());
        assert_eq!(r(&h, STATUS) & (1 << 16), 0, "no card");
        w(&h, INTERRUPT, INT_CTO_ERR);
        assert_eq!(r(&h, INTERRUPT), 0, "ERR follows the error bits");
    }

    #[test]
    fn a_masked_flag_is_not_latched() {
        let (h, _) = host(true);
        w(&h, IRPT_MASK, 0);
        command(&h, cmd(0, 0), 0);
        assert_eq!(r(&h, INTERRUPT), 0);
    }

    #[test]
    fn a_snapshot_round_trips_mid_transfer() {
        use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
        let save = |e: &Emmc| {
            let mut shape = MachineShape::new();
            shape.add_device("e", CLASS_NAME).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut c = wr.chunk("e", CLASS_NAME, STATE_VERSION).unwrap();
                e.save(&mut c).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let (h, _) = host(true);
        bring_up(&h);
        command(&h, cmd(17, 2) | CMD_ISDATA | TM_DAT_DIR, 1);
        r(&h, DATA);
        let bytes = save(&h);
        let (other, _) = host(true);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("e", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        other.load(&mut chunk.reader()).unwrap();
        assert_eq!(save(&other), bytes);
        assert_eq!(r(&other, DATA), r(&h, DATA));
    }
}
