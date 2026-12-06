//! The BCM2835 SD host controller, `sdhost`: Broadcom's own simple SD host,
//! driving a `sd.card` through a socket.
//!
//! The SoC has two SD hosts. The EMMC ([`super::emmc`]) is Arasan's SDHCI
//! and is documented in chapter 5 of *BCM2835 ARM Peripherals*; this one, at
//! bus address `0x7e202000`, is not documented by Broadcom at all, yet it is
//! the one the stock Raspberry Pi device trees give the card slot to and the
//! one the Zero's Linux kernel reads its card through.
//!
//! # Which host has the card
//!
//! On the board the slot's six lines are GPIO 48–53, and their function
//! select routes them: ALT0 to this controller, ALT3 to the EMMC. The model
//! does not route — both controllers hold the same socket (`slot`, default
//! `"sd0"`) and whichever one issues a command reaches the card. That is the
//! board's behaviour for any guest that does what a guest must, which is to
//! drive the card through the controller it muxed the pins to; a guest that
//! drives both at once at the same card is out of contract on hardware too.
//!
//! # Register map
//!
//! A `0x100`-byte window of 32-bit registers. Names and bit positions are
//! those of FreeBSD's driver (see "Sources"):
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x00` | `HC_COMMAND` | index (5:0), `READ` (6), `WRITE` (7), `RESPONSE_LONG` (9), `RESPONSE_NONE` (10), `BUSY` (11), `FAILED` (14), `ENABLE` (15); writing with `ENABLE` set issues the command |
//! | `0x04` | `HC_ARGUMENT` | the argument |
//! | `0x08` | `HC_TIMEOUTCOUNTER` | the data timeout, stored |
//! | `0x0c` | `HC_CLOCKDIVISOR` | the card clock divider (10:0), stored |
//! | `0x10`–`0x1c` | `HC_RESPONSE_0`–`_3` | the response |
//! | `0x20` | `HC_HOSTSTATUS` | `HAVEDATA` (0, computed), the error flags and `INT_BLOCK`/`INT_BUSY`; write 1 to clear |
//! | `0x30` | `HC_POWER` | the card's power switch (bit 0), stored |
//! | `0x34` | `HC_DEBUG` | the state machine (3:0, computed), the FIFO's fill in words (8:4, computed), the FIFO thresholds (stored) |
//! | `0x38` | `HC_HOSTCONFIG` | bus widths, and the `INT_DATA`/`INT_BLOCK`/`INT_BUSY` interrupt enables |
//! | `0x3c` | `HC_BLOCKSIZE` | the block length |
//! | `0x40` | `HC_DATAPORT` | the data FIFO, one 32-bit word per access |
//! | `0x50` | `HC_BLOCKCOUNT` | the number of blocks the next data command moves |
//!
//! Any other offset is storage that reads back what was written.
//!
//! # Commands
//!
//! A write to `HC_COMMAND` with `ENABLE` sends the index with `HC_ARGUMENT`.
//! `ENABLE` reads clear again once the command is over — at once here, see
//! "Time" — and `FAILED` is set beside it when the card did not answer a
//! command that expected a response, which also sets `TIMEOUT_CMD` in
//! `HC_HOSTSTATUS`. A short response's 32-bit payload lands in `RESPONSE_0`;
//! a long one fills all four registers with bits 127:0 of the R2, the CRC
//! byte **not** stripped (FreeBSD sets `SDHCI_QUIRK_DONT_SHIFT_RESPONSE` for
//! exactly this). With `BUSY` the controller waits out the card's busy
//! signal and raises `INT_BUSY` when it ends.
//!
//! # Data
//!
//! `READ` or `WRITE` opens a data phase of `HC_BLOCKCOUNT` blocks of
//! `HC_BLOCKSIZE` bytes through a 16-word FIFO. `HAVEDATA` (and the DMA
//! request) is up while a read has words for the host or a write has room;
//! `HC_DEBUG` bits 8:4 count the words in the FIFO, which is what a PIO
//! driver paces itself on. After the last block `INT_BLOCK` is raised and
//! the controller returns to idle; a multiple-block command is then ended by
//! the driver's own `CMD12`, as on the wire. A card that stops giving or
//! taking data mid-phase is `TIMEOUT_DATA`.
//!
//! # Interrupts
//!
//! The one output (GPU interrupt 56) is the OR of `HAVEDATA` under
//! `INT_DATA`, `INT_BLOCK` under its enable, and `INT_BUSY` under its enable.
//! The two completion flags only latch while their enable in
//! `HC_HOSTCONFIG` is set — a driver that polls a read to its end with
//! `INT_BLOCK` off must not find a stale flag at the next command — and the
//! error flags always latch. A data error is reported alongside `INT_BLOCK`,
//! a command error alongside `INT_BUSY` when one was being waited for, so a
//! driver waiting on either interrupt learns of the failure.
//!
//! # Time
//!
//! **Zero**, the card model's choice ([`crate::dev::sd::card`]): a command
//! completes inside the write that issues it, a busy period is over at once,
//! and a block is staged by the time `HAVEDATA` is visible. The card clock is
//! not modelled; the divider is stored.
//!
//! # Debug reads
//!
//! Reading `HC_DATAPORT` with `MemAttrs::debug` returns the next word without
//! consuming it; nothing else has a read side effect.
//!
//! # Sources
//!
//! Broadcom does not document this block. The register offsets, the command
//! and status bit assignments, the FIFO depth and the `HC_DEBUG` fill field
//! are taken from FreeBSD's `sys/arm/broadcom/bcm2835/bcm2835_sdhost.c`,
//! BSD-2-Clause:
//!
//! > Copyright (c) 2018 Klaus P. Ohrhallinger <k@7he.at>. All rights reserved.
//! > Based on bcm2835_sdhci.c: Copyright (c) 2012 Oleksandr Tymoshenko
//! > <gonzo@freebsd.org>. All rights reserved.
//! >
//! > Redistribution and use in source and binary forms, with or without
//! > modification, are permitted provided that the following conditions are
//! > met: 1. Redistributions of source code must retain the above copyright
//! > notice, this list of conditions and the following disclaimer.
//! > 2. Redistributions in binary form must reproduce the above copyright
//! > notice, this list of conditions and the following disclaimer in the
//! > documentation and/or other materials provided with the distribution.
//! >
//! > THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS "AS IS" AND ANY
//! > EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
//! > WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
//! > DISCLAIMED. IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE FOR ANY
//! > DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
//! > DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
//! > OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
//! > HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
//! > STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
//! > ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//! > POSSIBILITY OF SUCH DAMAGE.
//!
//! The pin routing (GPIO 48–53, ALT0 here and ALT3 to the EMMC) is the same
//! file's header comment and Peripherals §6.2's alternate-function table.
//! The DMA request number (13) and interrupt (56) are read as data out of the
//! SeedSigner OS kernel's device tree; that a completion flag latches only
//! while its interrupt is enabled, and what a driver needs of the
//! `HC_DEBUG` state field (see `FSM_*` below), were learnt black-box by
//! running that kernel against this model. The SD
//! Association's *Physical Layer Simplified Specification* says what the
//! card answers. No Linux, U-Boot or emulator source was consulted.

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
pub const CLASS_NAME: &str = "bcm2835.sdhost";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x100;

/// The interrupt output (GPU IRQ 56).
pub const IRQ_PIN: &str = "irq";
/// The DMA request (DREQ 13).
pub const DREQ_PIN: &str = "dreq";

/// The register lock's place in the SD ladder, as the EMMC's: below the
/// socket, above the card's own state.
const REGS_RANK: LockRank = LockRank::new(0x4d00);

// -- registers -----------------------------------------------------------------

const HC_COMMAND: u64 = 0x00;
const HC_ARGUMENT: u64 = 0x04;
const HC_TIMEOUTCOUNTER: u64 = 0x08;
const HC_CLOCKDIVISOR: u64 = 0x0c;
const HC_RESPONSE_0: u64 = 0x10;
const HC_RESPONSE_3: u64 = 0x1c;
const HC_HOSTSTATUS: u64 = 0x20;
const HC_POWER: u64 = 0x30;
const HC_DEBUG: u64 = 0x34;
const HC_HOSTCONFIG: u64 = 0x38;
const HC_BLOCKSIZE: u64 = 0x3c;
const HC_DATAPORT: u64 = 0x40;
const HC_BLOCKCOUNT: u64 = 0x50;

// -- HC_COMMAND ------------------------------------------------------------------

const CMD_INDEX: u32 = 0x3f;
const CMD_READ: u32 = 1 << 6;
const CMD_WRITE: u32 = 1 << 7;
/// How many response bits the controller clocks in. The card model's reply
/// already has the shape the command calls for, so nothing reads this
/// outside the tests; it is stored with the rest of `HC_COMMAND`.
#[cfg_attr(not(test), allow(dead_code))]
const CMD_RESPONSE_LONG: u32 = 1 << 9;
const CMD_RESPONSE_NONE: u32 = 1 << 10;
const CMD_BUSY: u32 = 1 << 11;
const CMD_FAILED: u32 = 1 << 14;
const CMD_ENABLE: u32 = 1 << 15;
/// The bits a write stores.
const CMD_MASK: u32 = 0xcfff;

// -- HC_HOSTSTATUS ---------------------------------------------------------------

const HSTS_HAVEDATA: u32 = 1 << 0;
const HSTS_ERROR_FIFO: u32 = 1 << 3;
const HSTS_TIMEOUT_CMD: u32 = 1 << 6;
const HSTS_TIMEOUT_DATA: u32 = 1 << 7;
const HSTS_INT_BLOCK: u32 = 1 << 9;
const HSTS_INT_BUSY: u32 = 1 << 10;
/// The latched flags: everything but the computed `HAVEDATA`.
const HSTS_LATCHED: u32 = 0x07f8;

// -- HC_HOSTCONFIG ---------------------------------------------------------------

const HCFG_INT_DATA: u32 = 1 << 4;
const HCFG_INT_BLOCK: u32 = 1 << 8;
const HCFG_INT_BUSY: u32 = 1 << 10;
/// The bits a write stores.
const HCFG_MASK: u32 = 0x07ff;

// -- HC_DEBUG --------------------------------------------------------------------

/// The state machine's field.
const DBG_FSM_MASK: u32 = 0xf;
/// The FIFO fill, in words.
const DBG_COUNT_SHIFT: u32 = 4;
const DBG_COUNT_MASK: u32 = 0x1f << DBG_COUNT_SHIFT;
/// The FIFO depth in words.
const FIFO_WORDS: usize = 16;

// The state machine's values are this model's own numbering: no source gives
// the silicon's. What a driver was seen to rely on, black-box, is that the
// field reads the same value whenever the controller is idle and a different
// one while a data phase is still moving words — it polls for the end of a
// transfer by waiting for the idle value to come back.

/// Powered off.
const FSM_IDENTMODE: u32 = 0x0;
/// Idle, between commands, powered (the card's own state is the card's
/// business).
const FSM_DATAMODE: u32 = 0x1;
/// A read is moving data from the card.
const FSM_READDATA: u32 = 0x2;
/// A write is moving data to the card.
const FSM_WRITEDATA: u32 = 0x3;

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
    /// Blocks after the current one.
    left: u32,
    /// The block length.
    block: usize,
}

impl Transfer {
    /// Whether the host has something to do: words to take, or room to give.
    fn wants_service(&self) -> bool {
        match self.dir {
            Dir::Read => self.pos < self.buf.len(),
            Dir::Write => self.buf.len() < self.block,
        }
    }

    /// The FIFO's fill as `HC_DEBUG` reports it: the words a read has
    /// staged, at most the FIFO's depth. A write's words go to the card as
    /// they arrive, so its FIFO is always empty.
    fn fifo_words(&self) -> u32 {
        match self.dir {
            Dir::Read => (self.buf.len() - self.pos).div_ceil(4).min(FIFO_WORDS) as u32,
            Dir::Write => 0,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    command: u32,
    argument: u32,
    timeout: u32,
    cdiv: u32,
    resp: [u32; 4],
    hsts: u32,
    power: u32,
    /// `HC_DEBUG`'s stored bits: everything but the state and the fill.
    debug: u32,
    hcfg: u32,
    blocksize: u32,
    blockcount: u32,
    /// Registers stored without interpretation, by offset.
    other: BTreeMap<u8, u32>,
    xfer: Option<Transfer>,
}

impl State {
    fn new() -> State {
        State {
            command: 0,
            argument: 0,
            timeout: 0,
            cdiv: 0,
            resp: [0; 4],
            hsts: 0,
            power: 0,
            debug: 0,
            hcfg: 0,
            blocksize: 0,
            blockcount: 0,
            other: BTreeMap::new(),
            xfer: None,
        }
    }

    /// Latch `flags`. The two completion flags only latch while their
    /// interrupt is enabled in `HC_HOSTCONFIG`; the error flags always do.
    fn raise(&mut self, flags: u32) {
        let mut keep = flags & !(HSTS_INT_BLOCK | HSTS_INT_BUSY);
        if self.hcfg & HCFG_INT_BLOCK != 0 {
            keep |= flags & HSTS_INT_BLOCK;
        }
        if self.hcfg & HCFG_INT_BUSY != 0 {
            keep |= flags & HSTS_INT_BUSY;
        }
        self.hsts |= keep & HSTS_LATCHED;
    }

    fn have_data(&self) -> bool {
        self.xfer.as_ref().is_some_and(Transfer::wants_service)
    }

    fn hoststatus(&self) -> u32 {
        self.hsts | (u32::from(self.have_data()) * HSTS_HAVEDATA)
    }

    fn irq(&self) -> bool {
        (self.have_data() && self.hcfg & HCFG_INT_DATA != 0)
            || (self.hsts & HSTS_INT_BLOCK != 0 && self.hcfg & HCFG_INT_BLOCK != 0)
            || (self.hsts & HSTS_INT_BUSY != 0 && self.hcfg & HCFG_INT_BUSY != 0)
    }

    fn dreq(&self) -> bool {
        self.have_data()
    }

    fn debug_reg(&self) -> u32 {
        let (fsm, words) = match &self.xfer {
            None => (FSM_DATAMODE, 0),
            Some(t) => (
                match t.dir {
                    Dir::Read => FSM_READDATA,
                    Dir::Write => FSM_WRITEDATA,
                },
                t.fifo_words(),
            ),
        };
        let fsm = if self.power & 1 == 0 {
            FSM_IDENTMODE
        } else {
            fsm
        };
        (self.debug & !(DBG_FSM_MASK | DBG_COUNT_MASK)) | fsm | (words << DBG_COUNT_SHIFT)
    }

    /// A data phase ended badly: drop it and say so.
    fn data_error(&mut self, card: Option<&Arc<SdCard>>, flag: u32) {
        if self.xfer.take().is_some()
            && let Some(card) = card
        {
            card.abort();
        }
        self.raise(flag | HSTS_INT_BLOCK);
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

/// The SDHOST controller.
#[derive(Debug)]
pub struct SdHost {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl SdHost {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind, or one this
    /// class does not know was given.
    pub fn new(props: &Props) -> Result<SdHost> {
        let mut r = props.reader();
        let slot_name = r.or("slot", String::from("sd0"))?;
        r.finish()?;
        Ok(SdHost::with_slot(
            slots::attach(props, &slot_name)?,
            slot_name,
        ))
    }

    /// Build one against a socket the caller already has.
    #[must_use]
    pub fn with_slot(slot: Arc<Slot>, slot_name: String) -> SdHost {
        let regs = Arc::new(Registers {
            slot,
            slot_name,
            state: Mutex::with_rank(REGS_RANK, State::new()),
            irq: Mutex::with_rank(LockRank::LEAF, None),
            dreq: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region: RegionRef = Arc::new(Region::io(
            "bcm2835.sdhost",
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        SdHost { regs, region }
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

    /// Issue the command `HC_COMMAND` names.
    fn issue(s: &mut State, card: Option<&Arc<SdCard>>, value: u32) {
        let index = (value & CMD_INDEX) as u8;
        let expects = value & CMD_RESPONSE_NONE == 0;
        let data = value & (CMD_READ | CMD_WRITE) != 0;
        // A new command ends whatever data phase the last one left.
        if s.xfer.take().is_some()
            && let Some(card) = card
        {
            card.abort();
        }
        // ENABLE is over by the time the write returns (see "Time").
        s.command = value & CMD_MASK & !(CMD_ENABLE | CMD_FAILED);
        let reply = card.map_or(Reply::None, |c| c.command(index, s.argument));
        match reply {
            Reply::None => {
                s.resp = [0; 4];
                if expects {
                    s.command |= CMD_FAILED;
                    s.hsts |= HSTS_TIMEOUT_CMD;
                    if value & CMD_BUSY != 0 {
                        s.raise(HSTS_INT_BUSY);
                    }
                    return;
                }
            }
            Reply::Short { value: v, .. } => s.resp = [v, 0, 0, 0],
            Reply::Long(words) => {
                // Bits 127:0, the CRC byte kept, the low word first.
                s.resp = [words[3], words[2], words[1], words[0]];
            }
        }
        if value & CMD_BUSY != 0 {
            // The busy period is already over.
            s.raise(HSTS_INT_BUSY);
        }
        if !data {
            return;
        }
        let Some(card) = card else { return };
        let block = (s.blocksize & 0x3ff) as usize;
        let blocks = s.blockcount;
        if block == 0 || blocks == 0 {
            s.raise(HSTS_INT_BLOCK);
            return;
        }
        let mut t = Transfer {
            dir: if value & CMD_READ != 0 {
                Dir::Read
            } else {
                Dir::Write
            },
            buf: Vec::new(),
            pos: 0,
            left: blocks - 1,
            block,
        };
        if t.dir == Dir::Read && !Self::fill(card, &mut t) {
            s.data_error(Some(card), HSTS_TIMEOUT_DATA);
            return;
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

    /// A whole block has moved through the FIFO: on to the next, or done.
    fn block_done(s: &mut State, card: Option<&Arc<SdCard>>) {
        let Some(mut t) = s.xfer.take() else {
            return;
        };
        if t.dir == Dir::Write && !card.is_some_and(|c| c.write_data(&t.buf) == Data::Moved) {
            s.data_error(card, HSTS_TIMEOUT_DATA);
            return;
        }
        s.blockcount = s.blockcount.saturating_sub(1);
        if t.left == 0 {
            s.raise(HSTS_INT_BLOCK);
            return;
        }
        t.left -= 1;
        match t.dir {
            Dir::Read => {
                if !card.is_some_and(|c| Self::fill(c, &mut t)) {
                    s.data_error(card, HSTS_TIMEOUT_DATA);
                    return;
                }
            }
            Dir::Write => t.buf.clear(),
        }
        s.xfer = Some(t);
    }

    /// Read a word from the FIFO.
    fn read_data(s: &mut State, card: Option<&Arc<SdCard>>) -> u32 {
        let Some(t) = s.xfer.as_mut().filter(|t| t.dir == Dir::Read) else {
            // An empty FIFO read is an underrun.
            s.hsts |= HSTS_ERROR_FIFO;
            return 0;
        };
        let v = Self::peek(t);
        t.pos = (t.pos + 4).min(t.buf.len());
        if t.pos >= t.buf.len() {
            Self::block_done(s, card);
        }
        v
    }

    /// The next word of a read without taking it.
    fn peek(t: &Transfer) -> u32 {
        (0..4).fold(0u32, |acc, i| {
            acc | t.buf.get(t.pos + i).map_or(0, |b| u32::from(*b) << (8 * i))
        })
    }

    /// Write a word to the FIFO.
    fn write_data(s: &mut State, card: Option<&Arc<SdCard>>, v: u32) {
        let Some(t) = s.xfer.as_mut().filter(|t| t.dir == Dir::Write) else {
            s.hsts |= HSTS_ERROR_FIFO;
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

    fn read_reg(s: &State, offset: u64) -> u32 {
        match offset {
            HC_COMMAND => s.command,
            HC_ARGUMENT => s.argument,
            HC_TIMEOUTCOUNTER => s.timeout,
            HC_CLOCKDIVISOR => s.cdiv,
            HC_RESPONSE_0..=HC_RESPONSE_3 => s.resp[((offset - HC_RESPONSE_0) / 4) as usize],
            HC_HOSTSTATUS => s.hoststatus(),
            HC_POWER => s.power,
            HC_DEBUG => s.debug_reg(),
            HC_HOSTCONFIG => s.hcfg,
            HC_BLOCKSIZE => s.blocksize,
            HC_DATAPORT => 0,
            HC_BLOCKCOUNT => s.blockcount,
            _ => s.other.get(&(offset as u8)).copied().unwrap_or(0),
        }
    }

    fn write_reg(s: &mut State, card: Option<&Arc<SdCard>>, offset: u64, v: u32) {
        match offset {
            HC_COMMAND => {
                if v & CMD_ENABLE != 0 {
                    Self::issue(s, card, v);
                } else {
                    s.command = v & CMD_MASK;
                }
            }
            HC_ARGUMENT => s.argument = v,
            HC_TIMEOUTCOUNTER => s.timeout = v,
            HC_CLOCKDIVISOR => s.cdiv = v & 0x7ff,
            HC_HOSTSTATUS => s.hsts &= !(v & HSTS_LATCHED),
            HC_POWER => {
                s.power = v & 1;
                if s.power == 0
                    && s.xfer.take().is_some()
                    && let Some(card) = card
                {
                    card.abort();
                }
            }
            HC_DEBUG => s.debug = v & !(DBG_FSM_MASK | DBG_COUNT_MASK),
            HC_HOSTCONFIG => s.hcfg = v & HCFG_MASK,
            HC_BLOCKSIZE => s.blocksize = v & 0x3ff,
            HC_DATAPORT => Self::write_data(s, card, v),
            HC_BLOCKCOUNT => s.blockcount = v & 0x1ff,
            HC_RESPONSE_0..=HC_RESPONSE_3 => {}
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
            if offset == HC_DATAPORT {
                if attrs.debug {
                    // A debugger's look at the FIFO pops nothing.
                    s.xfer
                        .as_ref()
                        .filter(|t| t.dir == Dir::Read)
                        .map_or(0, Self::peek)
                } else {
                    Self::read_data(&mut s, card.as_ref())
                }
            } else {
                Self::read_reg(&s, offset)
            }
        };
        dst.copy_from_slice(&v.to_le_bytes());
        if offset == HC_DATAPORT && !attrs.debug {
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

/// The `bcm2835.sdhost` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 SDHOST: Broadcom's own SD host, by PIO or a paced DMA, driving a sd.card",
    properties: &[PropertySpec {
        name: "slot",
        kind: ValueKind::Str,
        required: false,
        summary: "the card socket this controller drives, by name (default \"sd0\")",
    }],
    construct: |props| Ok(Box::new(SdHost::new(props)?)),
};

impl Device for SdHost {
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
                    message: String::from("the SD host drives `irq` and `dreq`"),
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
            s.command,
            s.argument,
            s.timeout,
            s.cdiv,
            s.resp[0],
            s.resp[1],
            s.resp[2],
            s.resp[3],
            s.hsts,
            s.power,
            s.debug,
            s.hcfg,
            s.blocksize,
            s.blockcount,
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
                w.write_u32(t.left)?;
                w.write_u32(t.block as u32)?;
            }
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::new();
        s.command = r.read_u32()? & CMD_MASK;
        s.argument = r.read_u32()?;
        s.timeout = r.read_u32()?;
        s.cdiv = r.read_u32()? & 0x7ff;
        for word in &mut s.resp {
            *word = r.read_u32()?;
        }
        s.hsts = r.read_u32()? & HSTS_LATCHED;
        s.power = r.read_u32()? & 1;
        s.debug = r.read_u32()? & !(DBG_FSM_MASK | DBG_COUNT_MASK);
        s.hcfg = r.read_u32()? & HCFG_MASK;
        s.blocksize = r.read_u32()? & 0x3ff;
        s.blockcount = r.read_u32()? & 0x1ff;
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
            let left = r.read_u32()?;
            let block = (r.read_u32()? & 0x3ff) as usize;
            if buf.len() > block || pos > buf.len() {
                return Err(Error::State(String::from(
                    "an SDHOST transfer whose buffer does not fit its block",
                )));
            }
            s.xfer = Some(Transfer {
                dir,
                buf,
                pos,
                left,
                block,
            });
        }
        *self.regs.state.lock() = s;
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for SdHost {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(SdHost::new(props)?)))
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

    fn host(with_card: bool) -> (SdHost, Arc<Slot>) {
        let slot = Arc::new(Slot::new());
        if with_card {
            slot.insert(card()).unwrap();
        }
        (
            SdHost::with_slot(Arc::clone(&slot), String::from("sd0")),
            slot,
        )
    }

    fn w(h: &SdHost, off: u64, v: u32) {
        h.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(h: &SdHost, off: u64) -> u32 {
        let mut b = [0u8; 4];
        h.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    /// Issue `cmd` (index and flags; `ENABLE` is added) with `arg`, and
    /// return `HC_RESPONSE_0`.
    fn command(h: &SdHost, cmd: u32, arg: u32) -> u32 {
        w(h, HC_HOSTSTATUS, HSTS_LATCHED);
        w(h, HC_ARGUMENT, arg);
        w(h, HC_COMMAND, cmd | CMD_ENABLE);
        assert_eq!(r(h, HC_COMMAND) & CMD_ENABLE, 0, "ENABLE clears when done");
        r(h, HC_RESPONSE_0)
    }

    /// Power, then the identification sequence: CMD0, CMD8, ACMD41, CMD2,
    /// CMD3, CMD7.
    fn bring_up(h: &SdHost) {
        w(h, HC_POWER, 1);
        w(h, HC_HOSTCONFIG, HCFG_INT_BUSY);
        command(h, CMD_RESPONSE_NONE, 0);
        assert_eq!(command(h, 8, 0x1aa) & 0xfff, 0x1aa);
        command(h, 55, 0);
        let ocr = command(h, 41, 0x40ff_8000);
        assert_ne!(ocr & (1 << 31), 0, "powered up");
        command(h, 2 | CMD_RESPONSE_LONG, 0);
        let r6 = command(h, 3, 0);
        command(h, 7 | CMD_BUSY, r6 & 0xffff_0000);
        assert_eq!(r(h, HC_HOSTSTATUS), HSTS_INT_BUSY, "the busy wait ended");
        w(h, HC_BLOCKSIZE, BLOCK as u32);
    }

    fn expected(block: usize) -> Vec<u8> {
        (0..BLOCK)
            .map(|i| block as u8 ^ ((block * BLOCK + i) as u8))
            .collect()
    }

    /// Drain one block as a PIO driver does: read the fill, take that many.
    fn read_block(h: &SdHost) -> Vec<u8> {
        let mut out = Vec::new();
        while out.len() < BLOCK {
            let words = (r(h, HC_DEBUG) & DBG_COUNT_MASK) >> DBG_COUNT_SHIFT;
            assert!(words > 0, "the FIFO has data while the block lasts");
            for _ in 0..words {
                out.extend_from_slice(&r(h, HC_DATAPORT).to_le_bytes());
            }
        }
        out
    }

    #[test]
    fn identification_keeps_the_long_response_crc() {
        let (h, slot) = host(true);
        bring_up(&h);
        command(&h, 7, 0);
        command(&h, 10 | CMD_RESPONSE_LONG, 0x0001_0000);
        let cid = slot.card().unwrap().identity().cid;
        // RESPONSE_3 is bits 127:96: the manufacturer in its top byte.
        assert_eq!(r(&h, HC_RESPONSE_3) >> 24, u32::from(cid[0]));
        // RESPONSE_0's low byte is the CRC7 and the end bit.
        assert_eq!(r(&h, HC_RESPONSE_0) & 1, 1, "the end bit is kept");
    }

    #[test]
    fn a_single_block_read_by_pio() {
        let (h, _) = host(true);
        bring_up(&h);
        w(&h, HC_HOSTCONFIG, HCFG_INT_DATA | HCFG_INT_BLOCK);
        w(&h, HC_BLOCKCOUNT, 1);
        command(&h, 17 | CMD_READ, 1);
        assert_eq!(r(&h, HC_HOSTSTATUS), HSTS_HAVEDATA);
        assert!(h.irq_asserted());
        assert!(h.dreq_asserted());
        assert_eq!(r(&h, HC_DEBUG) & DBG_FSM_MASK, FSM_READDATA);
        // A debugger's look pops nothing.
        let mut peek = [0u8; 4];
        h.regs
            .read(HC_DATAPORT, &mut peek, MemAttrs::DEFAULT.with_debug(true))
            .unwrap();
        assert_eq!(read_block(&h), expected(1));
        assert_eq!(&peek, &expected(1)[..4]);
        assert_eq!(r(&h, HC_HOSTSTATUS), HSTS_INT_BLOCK);
        assert_eq!(r(&h, HC_DEBUG) & DBG_FSM_MASK, FSM_DATAMODE);
        assert!(!h.dreq_asserted());
        w(&h, HC_HOSTSTATUS, HSTS_INT_BLOCK);
        assert!(!h.irq_asserted());
    }

    #[test]
    fn a_completion_flag_only_latches_while_enabled() {
        let (h, _) = host(true);
        bring_up(&h);
        w(&h, HC_HOSTCONFIG, HCFG_INT_DATA);
        w(&h, HC_BLOCKCOUNT, 1);
        command(&h, 17 | CMD_READ, 0);
        read_block(&h);
        assert_eq!(r(&h, HC_HOSTSTATUS), 0, "INT_BLOCK was not enabled");
    }

    #[test]
    fn a_multi_block_read_then_the_drivers_stop() {
        let (h, slot) = host(true);
        bring_up(&h);
        w(&h, HC_BLOCKCOUNT, 3);
        command(&h, 18 | CMD_READ, 0);
        for b in 0..3 {
            assert_eq!(read_block(&h), expected(b), "block {b}");
        }
        assert_eq!(r(&h, HC_BLOCKCOUNT), 0, "the count ran down");
        assert_eq!(r(&h, HC_HOSTSTATUS) & HSTS_HAVEDATA, 0);
        command(&h, 12 | CMD_BUSY, 0);
        assert_eq!((slot.card().unwrap().peek_status() >> 9) & 0xf, 4, "tran");
    }

    #[test]
    fn a_write_reaches_the_card() {
        let (h, slot) = host(true);
        bring_up(&h);
        w(&h, HC_BLOCKCOUNT, 1);
        command(&h, 24 | CMD_WRITE, 2);
        assert_eq!(r(&h, HC_HOSTSTATUS) & HSTS_HAVEDATA, HSTS_HAVEDATA);
        assert_eq!(r(&h, HC_DEBUG) & DBG_FSM_MASK, FSM_WRITEDATA);
        for i in 0..BLOCK / 4 {
            w(&h, HC_DATAPORT, 0xa5a5_0000 | i as u32);
        }
        assert_eq!(r(&h, HC_HOSTSTATUS) & HSTS_HAVEDATA, 0);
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
        w(&h, HC_POWER, 1);
        command(&h, 8, 0x1aa);
        assert_ne!(r(&h, HC_COMMAND) & CMD_FAILED, 0);
        assert_eq!(r(&h, HC_HOSTSTATUS), HSTS_TIMEOUT_CMD);
        w(&h, HC_HOSTSTATUS, HSTS_TIMEOUT_CMD);
        assert_eq!(r(&h, HC_HOSTSTATUS), 0, "write one to clear");
        // A command that expects nothing is sent, not failed.
        command(&h, CMD_RESPONSE_NONE, 0);
        assert_eq!(r(&h, HC_COMMAND) & CMD_FAILED, 0);
    }

    #[test]
    fn a_snapshot_round_trips_mid_transfer() {
        use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
        let save = |e: &SdHost| {
            let mut shape = MachineShape::new();
            shape.add_device("s", CLASS_NAME).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut c = wr.chunk("s", CLASS_NAME, STATE_VERSION).unwrap();
                e.save(&mut c).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let (h, _) = host(true);
        bring_up(&h);
        w(&h, HC_BLOCKCOUNT, 2);
        command(&h, 18 | CMD_READ, 1);
        r(&h, HC_DATAPORT);
        let bytes = save(&h);
        let (other, _) = host(true);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("s", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        other.load(&mut chunk.reader()).unwrap();
        assert_eq!(save(&other), bytes);
        assert_eq!(r(&other, HC_DEBUG), r(&h, HC_DEBUG));
        assert_eq!(r(&other, HC_DATAPORT), r(&h, HC_DATAPORT));
    }
}
