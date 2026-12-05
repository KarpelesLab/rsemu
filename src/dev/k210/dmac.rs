//! The K210's DMA controller: a six-channel Synopsys DW_axi_dmac.
//!
//! At `0x5000_0000` (SDK `platform.h`), mastering the system bus through
//! `space = mem`. Each channel moves one block from a source to a
//! destination, either side memory or a peripheral's data register paced by
//! the DesignWare hardware handshake; the sysctl's `dma_sel` fields decide
//! which peripheral request reaches which channel.
//!
//! ```text
//! object dmac "k210.dmac" { clock = clk_cpu, space = mem }
//! map mem 0x50000000 size 0x1000 = dmac
//! wire dmac.irq0 -> plic.irq27            # DMA0 … irq5 -> 32
//! wire sysctl.dma-ch0 -> dmac.req0
//! ```
//!
//! # Registers (SDK `dmac.h`, `dmac_t` and `dmac_channel_t`)
//!
//! Every register is 64 bits; 32- and 64-bit accesses (any width inside one
//! register) are honoured.
//!
//! | Offset | Name | Reset | |
//! | --- | --- | --- | --- |
//! | `0x00` | `id` | `0` `[?]` | read-only |
//! | `0x08` | `compver` | `0x3130_322a` `[?]` | read-only |
//! | `0x10` | `cfg` | `0` | `DMAC_EN` (bit 0), `INT_EN` (bit 1) |
//! | `0x18` | `chen` | `0` | `CHn_EN` (0–5) with write enables 8–13; `CHn_SUSP` 16–21 with 24–29; `CHn_ABORT` 32–37 with 40–45 |
//! | `0x30` | `intstatus` | `0` | bit *n*: channel *n* has a status bit set |
//! | `0x38`…`0x50` | `com_intclear`, `com_intstatus_en`, `com_intsignal_en`, `com_intstatus` | `0` | the common-register error interrupts: storage, never raised |
//! | `0x58` | `reset` | `0` | write bit 0: every register back to reset; reads zero at once |
//! | `0x100 + 0x100 n` | channel *n* | | below |
//!
//! | Channel offset | Name | Reset | |
//! | --- | --- | --- | --- |
//! | `0x00`, `0x08` | `sar`, `dar` | `0` | source and destination address |
//! | `0x10` | `block_ts` | `0` | items − 1, in source widths (22 bits) |
//! | `0x18` | `ctl` | `0` | `SINC` (4), `DINC` (6): 1 = fixed; `SRC_TR_WIDTH` (8–10), `DST_TR_WIDTH` (11–13); `SRC_MSIZE` (14–17), `DST_MSIZE` (18–21); the rest storage |
//! | `0x20` | `cfg` | `0` | `TT_FC` (32–34), `HS_SEL_SRC/DST` (35, 36), polarities (37, 38), `SRC_PER` (39–42), `DST_PER` (44–47), `CH_PRIOR` (49–51); the rest storage |
//! | `0x28` | `llp` | `0` | storage |
//! | `0x30` | `status` | `0` | source items completed in the block |
//! | `0x38`, `0x40` | `swhssrc`, `swhsdst` | `0` | software handshake: storage, each bit with its write enable |
//! | `0x48` | `blk_tfr_resume` | | write-only, ignored |
//! | `0x50`, `0x58` | `axi_id`, `axi_qos` | `0` | storage |
//! | `0x80` | `intstatus_en` | `0` `[?]` | which events are recorded in `intstatus` |
//! | `0x88` | `intstatus` | `0` | `BLOCK_TFR_DONE` (0), `DMA_TFR_DONE` (1), `SRC_TRANSCOMP` (3), `DST_TRANSCOMP` (4), `SRC_DEC_ERR` (5), `DST_DEC_ERR` (6), `SRC_SLV_ERR` (7), `DST_SLV_ERR` (8), `CH_SUSPENDED` (27), `CH_DISABLED` (28), `CH_ABORTED` (29) |
//! | `0x90` | `intsignal_en` | all ones `[?]` | which recorded events drive `irqN` |
//! | `0x98` | `intclear` | | write one to clear |
//!
//! `intsignal_en` resetting to all ones is inferred from the SDK: its
//! `dmac_irq_register` writes only `intstatus_en` and never touches
//! `intsignal_en`, and the completion interrupts it relies on fire on the
//! part. `intstatus_en` is reset clear: the SDK's `dmac_init` clears it on
//! every channel anyway.
//!
//! # A block
//!
//! Setting `CHn_EN` (with its write enable) latches `sar`, `dar`,
//! `block_ts`, `ctl` and `cfg` and starts the block: `block_ts + 1` items of
//! `SRC_TR_WIDTH` are read from the source, packed, and written in items of
//! `DST_TR_WIDTH` (8, 16, 32 or 64 bits; the 128- and 256-bit codes move 64
//! `[?]`), each address stepping by its width or staying put. When the last
//! item is written the channel clears its enable and records
//! `BLOCK_TFR_DONE` and `DMA_TFR_DONE` — the SDK's `dmac_wait_done` polls
//! the enable, `dmac_is_done` the status. Nothing runs while `DMAC_EN` is
//! clear or the channel is suspended.
//!
//! **Single block only.** `src_multblk_type`, `dst_multblk_type`, `llp`
//! and the shadow-register bits of `ctl` are stored and do nothing: the
//! SDK's drivers program contiguous single blocks everywhere, and its
//! linked-list helpers are called by nothing in it.
//!
//! # The handshake
//!
//! `TT_FC` says which sides are peripherals (1 and 6: the destination; 2
//! and 4: the source; 3, 5 and 7: both). A peripheral side with
//! `HS_SEL` = 0 (hardware, as `dmac_set_channel_param` programs it) waits on
//! the request input its `SRC_PER` / `DST_PER` names — `req0`…`req5`; the
//! SDK sets both to the channel number, and the sysctl routes the selected
//! peripheral's request to `dma-chN`. A request seen high (low, with the
//! polarity bit set) grants one burst of `MSIZE` items (1 to 256, fewer at
//! the end of the block), moved without looking again — the DesignWare
//! burst transaction; the peripheral's FIFO level and its `dmatdlr` /
//! `dmardlr` decide how much room that needs. Each completed burst records
//! `SRC_TRANSCOMP` / `DST_TRANSCOMP`. A memory side never waits, and a side
//! under software handshake (`HS_SEL` = 1) is treated as always ready `[?]`
//! — its request registers are storage. Peripheral flow control (`TT_FC`
//! 4–7) is not: the block is always `block_ts + 1` items.
//!
//! # Time
//!
//! The object's `clock` is the controller's (ACLK), and **one item is read
//! and written per tick, across all channels**. The highest `CH_PRIOR` wins
//! `[?]` (the databook's ordering is not public), and channels of equal
//! priority take turns.
//!
//! The controller is a lazily advanced device, for the reasons `rp.dma`
//! gives at length: the transfers of the ticks that have passed are made
//! whenever it is caught up — at every round's close and before every
//! access to its registers — and it publishes as its next event the tick a
//! running channel would complete on (at most [`MAX_BEATS_PER_CALL`] ahead),
//! or the tick after a request it waits on rose. A request rising *between*
//! catch-ups (a peripheral's FIFO draining at an event of its own) moves that
//! event to the next tick through the input itself, which stores a level and
//! tells the scheduler, nothing more. An enable counts from where its writer
//! stands (`LazyHandle::writer_tick`).
//!
//! # A bus master, and the re-entrancy contract
//!
//! Each item is planned under the state lock, the lock released for the
//! bus read, retaken to take the data in and plan the writes, released for
//! each write, and retaken to commit — **never held across a bus access or a
//! wire change**, so a channel may feed an SPI whose register write drives
//! this controller's own request input, or write this controller's own
//! registers. A channel disabled, aborted or reset by an access it made
//! drops the item.
//!
//! A bus error ends the channel: `SRC_DEC_ERR` / `DST_DEC_ERR` for an
//! address nothing answers, `SRC_SLV_ERR` / `DST_SLV_ERR` for one that
//! refused, and the enable clears.
//!
//! # Interrupts
//!
//! `irqN` is `INT_EN && (intstatus & intsignal_en) != 0` for channel *N*:
//! PLIC sources 27–32 (SDK `plic.h`, `IRQN_DMA0_INTERRUPT`).
//!
//! Sources: the Kendryte K210 datasheet (DMAC chapter); the Kendryte
//! standalone SDK (Apache-2.0, Copyright 2018 Canaan Inc.) `dmac.h` for the
//! register map and every field position, `dmac.c` for what firmware writes
//! and polls, `sysctl.h` for the request numbering, `platform.h` and
//! `plic.h`; the Synopsys DW_axi_dmac databook for the handshake, burst
//! and interrupt semantics. Reset values marked `[?]` are not in any of
//! them. The plan / access / commit shape is this tree's own `rp.dma`. No
//! emulator source was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::Width;
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{self, ClassSchema, PortDir};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "k210.dmac";
const STATE_VERSION: u32 = 1;

/// How many channels.
pub const CHANNELS: usize = 6;
/// The register window a machine maps.
pub const REGION_BYTES: u64 = 0x1000;
/// The request inputs, `req0`…`req5`: hardware handshake interface *n*.
pub const REQ_PREFIX: &str = "req";
/// The interrupt outputs, `irq0`…`irq5`.
pub const IRQ_PREFIX: &str = "irq";
/// The most items one catch-up makes, and the furthest apart two events
/// are while a channel can move.
pub const MAX_BEATS_PER_CALL: u64 = 1024;

const ID: u64 = 0x00;
const COMPVER: u64 = 0x08;
const CFG: u64 = 0x10;
const CHEN: u64 = 0x18;
const INTSTATUS: u64 = 0x30;
const COM_INTCLEAR: u64 = 0x38;
const COM_INTSTATUS_EN: u64 = 0x40;
const COM_INTSIGNAL_EN: u64 = 0x48;
const COM_INTSTATUS: u64 = 0x50;
const RESET: u64 = 0x58;
const CH_BASE: u64 = 0x100;
const CH_STRIDE: u64 = 0x100;

const SAR: u64 = 0x00;
const DAR: u64 = 0x08;
const BLOCK_TS: u64 = 0x10;
const CTL: u64 = 0x18;
const CH_CFG: u64 = 0x20;
const LLP: u64 = 0x28;
const STATUS: u64 = 0x30;
const SWHSSRC: u64 = 0x38;
const SWHSDST: u64 = 0x40;
const BLK_TFR_RESUME: u64 = 0x48;
const AXI_ID: u64 = 0x50;
const AXI_QOS: u64 = 0x58;
const INTSTATUS_EN: u64 = 0x80;
const CH_INTSTATUS: u64 = 0x88;
const INTSIGNAL_EN: u64 = 0x90;
const INTCLEAR: u64 = 0x98;

/// `compver` `[?]`: "1.02*".
const COMPVER_VALUE: u64 = 0x3130_322a;

const CFG_DMAC_EN: u64 = 1 << 0;
const CFG_INT_EN: u64 = 1 << 1;

const BLOCK_TS_MASK: u64 = 0x3f_ffff;
const COM_INT_MASK: u64 = 0x10f;

/// `CHx_INTSTATUS` bits (SDK `dmac.h`, DW_axi_dmac).
const BLOCK_TFR_DONE: u64 = 1 << 0;
const DMA_TFR_DONE: u64 = 1 << 1;
const SRC_TRANSCOMP: u64 = 1 << 3;
const DST_TRANSCOMP: u64 = 1 << 4;
const SRC_DEC_ERR: u64 = 1 << 5;
const DST_DEC_ERR: u64 = 1 << 6;
const SRC_SLV_ERR: u64 = 1 << 7;
const DST_SLV_ERR: u64 = 1 << 8;
const CH_SUSPENDED: u64 = 1 << 27;
const CH_DISABLED: u64 = 1 << 28;
const CH_ABORTED: u64 = 1 << 29;

/// No event pending.
const NEVER: u64 = u64::MAX;
/// How many bytes a channel may hold between its read and its writes.
const PACK_BYTES: u64 = 16;

/// The bytes an item of transfer-width code `code` holds.
fn width_bytes(code: u64) -> u64 {
    1 << code.min(3)
}

fn width_of(bytes: u64) -> Width {
    match bytes {
        1 => Width::U8,
        2 => Width::U16,
        4 => Width::U32,
        _ => Width::U64,
    }
}

/// `MSIZE` in items.
fn burst_items(code: u64) -> u64 {
    1 << [0, 2, 3, 4, 5, 6, 7, 8][code.min(7) as usize]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Channel {
    sar: u64,
    dar: u64,
    block_ts: u64,
    ctl: u64,
    cfg: u64,
    llp: u64,
    swhssrc: u64,
    swhsdst: u64,
    axi_id: u64,
    axi_qos: u64,
    intstatus_en: u64,
    intstatus: u64,
    intsignal_en: u64,
    // The block under way, latched at enable.
    run_ctl: u64,
    run_cfg: u64,
    items: u64,
    src: u64,
    dst: u64,
    /// Source items read.
    read: u64,
    /// Bytes read and not yet written, oldest in the low bytes.
    pack: u128,
    pack_len: u64,
    /// Bytes left of the burst a request granted, per side.
    src_burst: u64,
    dst_burst: u64,
    /// Bumped whenever the block is started, stopped or reset, so an item
    /// planned before cannot commit into another.
    generation: u64,
}

impl Channel {
    const RESET: Channel = Channel {
        sar: 0,
        dar: 0,
        block_ts: 0,
        ctl: 0,
        cfg: 0,
        llp: 0,
        swhssrc: 0,
        swhsdst: 0,
        axi_id: 0,
        axi_qos: 0,
        intstatus_en: 0,
        intstatus: 0,
        intsignal_en: u64::MAX,
        run_ctl: 0,
        run_cfg: 0,
        items: 0,
        src: 0,
        dst: 0,
        read: 0,
        pack: 0,
        pack_len: 0,
        src_burst: 0,
        dst_burst: 0,
        generation: 0,
    };

    fn src_width(&self) -> u64 {
        width_bytes((self.run_ctl >> 8) & 7)
    }

    fn dst_width(&self) -> u64 {
        width_bytes((self.run_ctl >> 11) & 7)
    }

    fn src_fixed(&self) -> bool {
        self.run_ctl & (1 << 4) != 0
    }

    fn dst_fixed(&self) -> bool {
        self.run_ctl & (1 << 6) != 0
    }

    fn tt_fc(&self) -> u64 {
        (self.run_cfg >> 32) & 7
    }

    /// The source waits on a hardware request.
    fn src_handshaked(&self) -> bool {
        matches!(self.tt_fc(), 2 | 3 | 4 | 5 | 7) && self.run_cfg & (1 << 35) == 0
    }

    fn dst_handshaked(&self) -> bool {
        matches!(self.tt_fc(), 1 | 3 | 5 | 6 | 7) && self.run_cfg & (1 << 36) == 0
    }

    fn src_per(&self) -> (usize, bool) {
        (
            ((self.run_cfg >> 39) & 0xf) as usize,
            self.run_cfg & (1 << 37) != 0,
        )
    }

    fn dst_per(&self) -> (usize, bool) {
        (
            ((self.run_cfg >> 44) & 0xf) as usize,
            self.run_cfg & (1 << 38) != 0,
        )
    }

    fn priority(&self) -> u64 {
        (self.run_cfg >> 49) & 7
    }

    /// Record `bits` in `intstatus`, as far as `intstatus_en` lets them.
    fn raise(&mut self, bits: u64) {
        self.intstatus |= bits & self.intstatus_en;
    }

    /// Whether every byte of the block has been written.
    fn finished(&self) -> bool {
        self.read >= self.items && self.pack_len < self.dst_width()
    }

    fn start(&mut self) {
        self.run_ctl = self.ctl;
        self.run_cfg = self.cfg;
        self.items = (self.block_ts & BLOCK_TS_MASK) + 1;
        self.src = self.sar;
        self.dst = self.dar;
        self.read = 0;
        self.pack = 0;
        self.pack_len = 0;
        self.src_burst = 0;
        self.dst_burst = 0;
        self.generation = self.generation.wrapping_add(1);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    cfg: u64,
    /// `CHn_EN`, one bit each.
    enabled: u8,
    /// `CHn_SUSP`, one bit each.
    suspended: u8,
    com_intstatus_en: u64,
    com_intsignal_en: u64,
    ch: [Channel; CHANNELS],
    /// The channel that moved last, for the turn-taking.
    last: u8,
}

impl State {
    const RESET: State = State {
        cfg: 0,
        enabled: 0,
        suspended: 0,
        com_intstatus_en: 0,
        com_intsignal_en: 0,
        ch: [Channel::RESET; CHANNELS],
        last: CHANNELS as u8 - 1,
    };

    fn active(&self, n: usize) -> bool {
        self.cfg & CFG_DMAC_EN != 0 && (self.enabled & !self.suspended) & (1 << n) != 0
    }

    fn idle(&self) -> bool {
        (0..CHANNELS).all(|n| !self.active(n))
    }

    fn chen(&self) -> u64 {
        u64::from(self.enabled) | (u64::from(self.suspended) << 16)
    }

    fn irq(&self, n: usize) -> bool {
        let c = &self.ch[n];
        self.cfg & CFG_INT_EN != 0 && c.intstatus & c.intsignal_en != 0
    }

    /// The channel is done: clear its enable and say so.
    fn complete(&mut self, n: usize) {
        self.enabled &= !(1 << n);
        let c = &mut self.ch[n];
        c.generation = c.generation.wrapping_add(1);
        c.raise(BLOCK_TFR_DONE | DMA_TFR_DONE);
    }

    /// The channel stops on a bus error.
    fn fault(&mut self, n: usize, bits: u64) {
        self.enabled &= !(1 << n);
        let c = &mut self.ch[n];
        c.generation = c.generation.wrapping_add(1);
        c.raise(bits);
    }

    fn read_reg(&self, offset: u64) -> u64 {
        if offset >= CH_BASE {
            let n = ((offset - CH_BASE) / CH_STRIDE) as usize;
            if n >= CHANNELS {
                return 0;
            }
            let c = &self.ch[n];
            return match (offset - CH_BASE) % CH_STRIDE {
                SAR => c.sar,
                DAR => c.dar,
                BLOCK_TS => c.block_ts,
                CTL => c.ctl,
                CH_CFG => c.cfg,
                LLP => c.llp,
                STATUS => c.read.min(c.items) & BLOCK_TS_MASK,
                SWHSSRC => c.swhssrc,
                SWHSDST => c.swhsdst,
                AXI_ID => c.axi_id,
                AXI_QOS => c.axi_qos,
                INTSTATUS_EN => c.intstatus_en,
                CH_INTSTATUS => c.intstatus,
                INTSIGNAL_EN => c.intsignal_en,
                _ => 0,
            };
        }
        match offset {
            ID => 0,
            COMPVER => COMPVER_VALUE,
            CFG => self.cfg,
            CHEN => self.chen(),
            INTSTATUS => (0..CHANNELS)
                .filter(|&n| self.ch[n].intstatus != 0)
                .fold(0, |acc, n| acc | (1 << n)),
            COM_INTSTATUS_EN => self.com_intstatus_en,
            COM_INTSIGNAL_EN => self.com_intsignal_en,
            // Nothing raises a common-register interrupt, and the clear and
            // the reset read zero.
            COM_INTCLEAR | COM_INTSTATUS | RESET => 0,
            _ => 0,
        }
    }

    /// A write of `value` to the bits `mask` covers. Returns whether a
    /// channel was started.
    fn write_reg(&mut self, offset: u64, value: u64, mask: u64) -> bool {
        let merge = |old: u64| (old & !mask) | (value & mask);
        let value = value & mask;
        if offset >= CH_BASE {
            let n = ((offset - CH_BASE) / CH_STRIDE) as usize;
            if n >= CHANNELS {
                return false;
            }
            let c = &mut self.ch[n];
            match (offset - CH_BASE) % CH_STRIDE {
                SAR => c.sar = merge(c.sar),
                DAR => c.dar = merge(c.dar),
                BLOCK_TS => c.block_ts = merge(c.block_ts) & BLOCK_TS_MASK,
                CTL => c.ctl = merge(c.ctl),
                CH_CFG => c.cfg = merge(c.cfg),
                LLP => c.llp = merge(c.llp),
                SWHSSRC => c.swhssrc = handshake_write(c.swhssrc, value),
                SWHSDST => c.swhsdst = handshake_write(c.swhsdst, value),
                AXI_ID => c.axi_id = merge(c.axi_id),
                AXI_QOS => c.axi_qos = merge(c.axi_qos),
                INTSTATUS_EN => c.intstatus_en = merge(c.intstatus_en),
                INTSIGNAL_EN => c.intsignal_en = merge(c.intsignal_en),
                INTCLEAR => c.intstatus &= !value,
                // Resumes a multi-block transfer, which never pauses here.
                BLK_TFR_RESUME => {}
                // STATUS and CH_INTSTATUS are read-only.
                _ => {}
            }
            return false;
        }
        match offset {
            CFG => self.cfg = merge(self.cfg) & (CFG_DMAC_EN | CFG_INT_EN),
            CHEN => return self.write_chen(value),
            COM_INTSTATUS_EN => self.com_intstatus_en = merge(self.com_intstatus_en) & COM_INT_MASK,
            COM_INTSIGNAL_EN => {
                self.com_intsignal_en = merge(self.com_intsignal_en) & COM_INT_MASK;
            }
            RESET if value & 1 != 0 => {
                let generations = self.ch.map(|c| c.generation.wrapping_add(1));
                *self = State::RESET;
                for (c, g) in self.ch.iter_mut().zip(generations) {
                    c.generation = g;
                }
            }
            // Clears bits that never set.
            COM_INTCLEAR => {}
            _ => {}
        }
        false
    }

    /// `chen`: each bit moves only with its write enable.
    fn write_chen(&mut self, value: u64) -> bool {
        let mut started = false;
        for n in 0..CHANNELS {
            let bit = 1u8 << n;
            if value & (1 << (40 + n)) != 0 && value & (1 << (32 + n)) != 0 {
                if self.enabled & bit != 0 {
                    self.enabled &= !bit;
                    let c = &mut self.ch[n];
                    c.generation = c.generation.wrapping_add(1);
                    c.raise(CH_ABORTED);
                }
                continue;
            }
            if value & (1 << (24 + n)) != 0 {
                let want = value & (1 << (16 + n)) != 0;
                if want && self.suspended & bit == 0 {
                    self.suspended |= bit;
                    if self.enabled & bit != 0 {
                        self.ch[n].raise(CH_SUSPENDED);
                    }
                } else if !want {
                    self.suspended &= !bit;
                }
            }
            if value & (1 << (8 + n)) != 0 {
                let want = value & (1 << n) != 0;
                let was = self.enabled & bit != 0;
                if want && !was {
                    self.enabled |= bit;
                    self.ch[n].start();
                    started = true;
                } else if !want && was {
                    self.enabled &= !bit;
                    let c = &mut self.ch[n];
                    c.generation = c.generation.wrapping_add(1);
                    c.raise(CH_DISABLED);
                }
            }
        }
        started
    }
}

/// A software-handshake register: bits 0, 2 and 4 each move only with the
/// write-enable bit above them, which reads zero.
fn handshake_write(old: u64, value: u64) -> u64 {
    let mut out = old;
    for bit in [0, 2, 4] {
        if value & (1 << (bit + 1)) != 0 {
            out = (out & !(1 << bit)) | (value & (1 << bit));
        }
    }
    out
}

/// One item's read, planned.
#[derive(Debug, Clone, Copy)]
struct Read {
    addr: u64,
    width: u64,
}

/// One write, planned.
#[derive(Debug, Clone, Copy)]
struct Write {
    addr: u64,
    width: u64,
    value: u64,
}

struct Shared {
    state: Mutex<State>,
    /// Each request input's resolved level. Atomics: the inbound wire path
    /// takes no lock and can run inside a peripheral's critical section.
    req: [AtomicBool; CHANNELS],
    irqs: Mutex<[Option<WireSource>; CHANNELS]>,
    /// The space this controller masters, weakly: the machine owns it.
    bus: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
    tick: AtomicU64,
    /// The tick of the enable that last woke a channel: ticks up to it are
    /// not transfer opportunities.
    hold: AtomicU64,
    /// Channels found with their request standing when the next event was
    /// last worked out. Derived.
    standing: AtomicU64,
    /// Request inputs an enabled channel waits on, one bit each. Derived.
    waiting: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish_non_exhaustive()
    }
}

impl Shared {
    fn new() -> Shared {
        Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
            req: core::array::from_fn(|_| AtomicBool::new(false)),
            irqs: Mutex::with_rank(LockRank::WIRE, [const { None }; CHANNELS]),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            hold: AtomicU64::new(0),
            standing: AtomicU64::new(0),
            waiting: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: LazyLink::new(),
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NEVER => None,
            at => Some(at),
        }
    }

    /// Whether handshake interface `per` is requesting, through `invert`.
    fn request(&self, per: usize, invert: bool) -> bool {
        self.req
            .get(per)
            .is_some_and(|r| r.load(Ordering::Relaxed) != invert)
    }

    fn src_open(&self, c: &Channel) -> bool {
        !c.src_handshaked() || c.src_burst > 0 || {
            let (per, pol) = c.src_per();
            self.request(per, pol)
        }
    }

    fn dst_open(&self, c: &Channel) -> bool {
        !c.dst_handshaked() || c.dst_burst > 0 || {
            let (per, pol) = c.dst_per();
            self.request(per, pol)
        }
    }

    fn can_read(&self, c: &Channel) -> bool {
        c.read < c.items && c.pack_len + c.src_width() <= PACK_BYTES && self.src_open(c)
    }

    fn can_write(&self, c: &Channel) -> bool {
        c.pack_len >= c.dst_width() && self.dst_open(c)
    }

    /// Work out and publish the next tick a round has to end on, for a
    /// controller caught up to `here`.
    fn republish(&self, state: &State, here: u64) {
        let base = here.max(self.hold.load(Ordering::Relaxed));
        let was = self.standing.load(Ordering::Relaxed);
        let (mut next, mut standing, mut waiting) = (NEVER, 0u64, 0u64);
        for n in 0..CHANNELS {
            if !state.active(n) {
                continue;
            }
            let c = &state.ch[n];
            let left = (c.items - c.read.min(c.items)).max(1);
            let mut blocked = false;
            let wants = [
                (c.src_handshaked() && c.src_burst == 0 && c.read < c.items).then(|| c.src_per()),
                (c.dst_handshaked() && c.dst_burst == 0).then(|| c.dst_per()),
            ];
            for (per, pol) in wants.iter().flatten().copied() {
                if !self.request(per, pol) {
                    blocked = true;
                    if per < CHANNELS {
                        waiting |= 1 << per;
                    }
                }
            }
            if blocked {
                continue;
            }
            let cycles = if wants.iter().all(Option::is_none) {
                left
            } else {
                standing |= 1 << n;
                // A request that has just risen is answered next tick.
                if was & (1 << n) == 0 { 1 } else { left }
            };
            next = next.min(base.saturating_add(cycles.clamp(1, MAX_BEATS_PER_CALL)));
        }
        self.standing.store(standing, Ordering::Relaxed);
        self.waiting.store(waiting, Ordering::Relaxed);
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// A request input rose: if a channel waits on it, it is answered on
    /// the next tick. Lock-free; called from the input's sink.
    fn request_rose(&self, per: usize) {
        if self.waiting.load(Ordering::Relaxed) & (1 << per) == 0 {
            return;
        }
        let at = self.tick.load(Ordering::Relaxed).saturating_add(1);
        self.next_event.fetch_min(at, Ordering::Relaxed);
        if let Some(handle) = self.lazy.handle() {
            handle.event_moved();
        }
    }

    fn bus(&self) -> Option<(Arc<AddressSpace>, RequesterId)> {
        let handle = self.bus.lock().clone()?;
        Some((handle.0.upgrade()?, handle.1))
    }

    /// Choose this tick's channel and plan its read. Lock held, nothing
    /// called outward.
    fn plan(&self, state: &mut State) -> Option<(usize, u64, Option<Read>)> {
        let mut best: Option<(u64, usize)> = None;
        for i in 1..=CHANNELS {
            let n = (usize::from(state.last) + i) % CHANNELS;
            if !state.active(n) {
                continue;
            }
            let c = &state.ch[n];
            if !self.can_read(c) && !self.can_write(c) {
                continue;
            }
            let prio = c.priority();
            if best.is_none_or(|(p, _)| prio > p) {
                best = Some((prio, n));
            }
        }
        let (_, n) = best?;
        state.last = n as u8;
        let can_read = self.can_read(&state.ch[n]);
        let c = &mut state.ch[n];
        let read = can_read.then(|| {
            let width = c.src_width();
            if c.src_handshaked() && c.src_burst == 0 {
                let (msize, left) = ((c.run_ctl >> 14) & 0xf, c.items - c.read);
                c.src_burst = burst_items(msize).min(left) * width;
            }
            Read { addr: c.src, width }
        });
        Some((n, c.generation, read))
    }

    /// Take a read item in, or the error. Lock held.
    fn commit_read(state: &mut State, n: usize, generation: u64, got: MemResult<u64>) -> bool {
        let c = &mut state.ch[n];
        if c.generation != generation {
            return false;
        }
        let width = c.src_width();
        match got {
            Err(e) => {
                state.fault(
                    n,
                    if e == BusError::Unassigned {
                        SRC_DEC_ERR
                    } else {
                        SRC_SLV_ERR
                    },
                );
                false
            }
            Ok(value) => {
                let value = u128::from(value) & ((1u128 << (width * 8)) - 1);
                c.pack |= value << (c.pack_len * 8);
                c.pack_len += width;
                c.read += 1;
                if !c.src_fixed() {
                    c.src = c.src.wrapping_add(width);
                }
                if c.src_handshaked() && c.src_burst > 0 {
                    c.src_burst = c.src_burst.saturating_sub(width);
                    if c.src_burst == 0 {
                        c.raise(SRC_TRANSCOMP);
                    }
                }
                true
            }
        }
    }

    /// Plan the next write, taking its bytes. Lock held.
    fn plan_write(&self, state: &mut State, n: usize, generation: u64) -> Option<Write> {
        let open = state.active(n) && self.can_write(&state.ch[n]);
        let c = &mut state.ch[n];
        if c.generation != generation || !open {
            return None;
        }
        let width = c.dst_width();
        if c.dst_handshaked() && c.dst_burst == 0 {
            let msize = (c.run_ctl >> 18) & 0xf;
            let left = (c.items - c.read) * c.src_width() + c.pack_len;
            c.dst_burst = (burst_items(msize) * width).min(left.max(width));
        }
        let value = (c.pack & ((1u128 << (width * 8)) - 1)) as u64;
        c.pack >>= width * 8;
        c.pack_len -= width;
        let write = Write {
            addr: c.dst,
            width,
            value,
        };
        if !c.dst_fixed() {
            c.dst = c.dst.wrapping_add(width);
        }
        Some(write)
    }

    fn commit_write(state: &mut State, n: usize, generation: u64, done: MemResult) {
        let c = &mut state.ch[n];
        if c.generation != generation {
            return;
        }
        match done {
            Err(e) => {
                state.fault(
                    n,
                    if e == BusError::Unassigned {
                        DST_DEC_ERR
                    } else {
                        DST_SLV_ERR
                    },
                );
            }
            Ok(()) => {
                if c.dst_handshaked() && c.dst_burst > 0 {
                    c.dst_burst = c.dst_burst.saturating_sub(c.dst_width());
                    if c.dst_burst == 0 {
                        c.raise(DST_TRANSCOMP);
                    }
                }
            }
        }
    }

    /// One tick's item, if any channel can move. The re-entrancy contract
    /// written out: no lock across a bus access, none across a wire.
    fn step(&self, bus: &AddressSpace, attrs: MemAttrs) -> bool {
        let planned = self.plan(&mut self.state.lock());
        let Some((n, generation, read)) = planned else {
            return false;
        };
        if let Some(read) = read {
            let got = bus.read(read.addr, width_of(read.width), attrs);
            if !Self::commit_read(&mut self.state.lock(), n, generation, got) {
                self.refresh_irq();
                return true;
            }
        }
        loop {
            let planned = self.plan_write(&mut self.state.lock(), n, generation);
            let Some(write) = planned else {
                break;
            };
            let done = bus.write(write.addr, width_of(write.width), write.value, attrs);
            Self::commit_write(&mut self.state.lock(), n, generation, done);
        }
        {
            let mut state = self.state.lock();
            let c = &state.ch[n];
            if c.generation == generation && state.enabled & (1 << n) != 0 && c.finished() {
                state.complete(n);
            }
        }
        self.refresh_irq();
        true
    }

    /// Let `ticks` ticks pass, making their items. Returns how many were
    /// worked through.
    fn pump(&self, ticks: u64) -> u64 {
        let Some((bus, requester)) = self.bus() else {
            return ticks;
        };
        let attrs = MemAttrs::DEFAULT.with_requester(requester);
        let mut beats = 0;
        while beats < ticks.min(MAX_BEATS_PER_CALL) {
            if !self.step(&bus, attrs) {
                break;
            }
            beats += 1;
        }
        beats
    }

    fn advance_to(&self, tick: u64) {
        let from = self.tick.load(Ordering::Relaxed);
        if tick <= from {
            return;
        }
        self.tick.store(tick, Ordering::Relaxed);
        if self.state.lock().idle() {
            self.next_event.store(NEVER, Ordering::Relaxed);
            return;
        }
        let start = from.max(self.hold.load(Ordering::Relaxed));
        if tick > start {
            self.pump(tick - start);
        }
        self.republish(&self.state.lock(), tick);
    }

    /// Drive the six outputs. Called with **no lock held**.
    fn refresh_irq(&self) {
        let levels: [bool; CHANNELS] = {
            let state = self.state.lock();
            core::array::from_fn(|n| state.irq(n))
        };
        let irqs = self.irqs.lock().clone();
        for (irq, level) in irqs.iter().zip(levels) {
            if let Some(irq) = irq {
                irq.set(Level::from_bool(level));
            }
        }
    }

    fn reset_registers(&self) {
        {
            let mut state = self.state.lock();
            let generations = state.ch.map(|c| c.generation.wrapping_add(1));
            *state = State::RESET;
            for (c, g) in state.ch.iter_mut().zip(generations) {
                c.generation = g;
            }
            self.republish(&state, self.tick.load(Ordering::Relaxed));
        }
        self.refresh_irq();
    }
}

/// The register block on the bus.
#[derive(Debug)]
struct Regs(Arc<Shared>);

/// The register an access of `len` bytes at `offset` falls in, the byte
/// lane it starts on, and whether it stays inside it.
fn split(offset: u64, len: usize) -> Option<(u64, u64, u64)> {
    let lane = offset & 7;
    if !matches!(len, 1 | 2 | 4 | 8) || lane as usize + len > 8 {
        return None;
    }
    let mask = if len == 8 {
        u64::MAX
    } else {
        ((1u64 << (len * 8)) - 1) << (lane * 8)
    };
    Some((offset & !7, lane, mask))
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let Some((reg, lane, _)) = split(offset, dst.len()) else {
            return Err(BusError::BadAccess);
        };
        let shared = &self.0;
        // No read here has a side effect; a debugger's just does not catch
        // the controller up first.
        let value = if attrs.debug {
            shared.state.lock().read_reg(reg)
        } else {
            shared.lazy.sync(shared.tick.load(Ordering::Relaxed));
            let value = shared.state.lock().read_reg(reg);
            shared.lazy.settle(shared.next_event_tick());
            value
        };
        let bytes = value.to_le_bytes();
        dst.copy_from_slice(&bytes[lane as usize..lane as usize + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let Some((reg, lane, mask)) = split(offset, src.len()) else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write would start a channel or acknowledge an
            // interrupt; refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        let mut bytes = [0u8; 8];
        bytes[lane as usize..lane as usize + src.len()].copy_from_slice(src);
        let value = u64::from_le_bytes(bytes);
        let shared = &self.0;
        shared.lazy.sync(shared.tick.load(Ordering::Relaxed));
        let writer = shared
            .lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0));
        let tick = shared.tick.load(Ordering::Relaxed);
        {
            let mut state = shared.state.lock();
            let was_idle = state.idle();
            let started = state.write_reg(reg, value, mask);
            if started && was_idle {
                // The first item comes the tick after the write that
                // enabled it, counted from where its writer stands.
                shared
                    .hold
                    .store(writer.map_or(tick, |w| w.max(tick)), Ordering::Relaxed);
                shared.standing.store(0, Ordering::Relaxed);
            }
            shared.republish(&state, tick);
        }
        shared.refresh_irq();
        shared.lazy.settle(shared.next_event_tick());
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// One request input, with the wired OR of everything driving it.
#[derive(Debug)]
struct ReqPin {
    shared: Arc<Shared>,
    index: usize,
    drivers: FanIn,
}

impl WireSink for ReqPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        // No device lock and no outward call: the transfer this asks for is
        // made when the controller is next caught up.
        self.drivers.set(src, level);
        let high = self.drivers.resolve(Resolve::Or).is_high();
        let was = self.shared.req[self.index].swap(high, Ordering::Relaxed);
        if high && !was {
            self.shared.request_rose(self.index);
        }
    }
}

/// The K210 DMA controller.
#[derive(Debug)]
pub struct Dmac {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The request pins handed out, kept alive here: a net holds its sinks
    /// weakly.
    pins: Mutex<Vec<Arc<ReqPin>>>,
}

impl Dmac {
    /// Validate `props` and build the device. The class takes no
    /// properties of its own; `clock` and `space` are the machine's.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a property this class does not know.
    pub fn new(props: &Props) -> Result<Dmac> {
        props.reader().finish()?;
        Ok(Dmac::default())
    }

    /// Point the controller at the space it masters.
    ///
    /// Normally done by [`Instance::bind`] from the object's `space =`
    /// property; a test that builds its own space calls this.
    pub fn attach_bus(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.shared.bus.lock() = Some((Arc::downgrade(space), requester));
    }

    /// Whether channel `n` is enabled (its transfer not yet done).
    #[must_use]
    pub fn is_busy(&self, n: usize) -> bool {
        n < CHANNELS && self.shared.state.lock().enabled & (1 << n) != 0
    }
}

impl Default for Dmac {
    fn default() -> Dmac {
        let shared = Arc::new(Shared::new());
        let region = Arc::new(Region::io(
            "dmac",
            REGION_BYTES,
            Arc::new(Regs(Arc::clone(&shared))),
        ));
        Dmac {
            shared,
            region,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }
}

fn save_channel(w: &mut ChunkWriter<'_>, c: &Channel) -> Result<()> {
    for v in [
        c.sar,
        c.dar,
        c.block_ts,
        c.ctl,
        c.cfg,
        c.llp,
        c.swhssrc,
        c.swhsdst,
        c.axi_id,
        c.axi_qos,
        c.intstatus_en,
        c.intstatus,
        c.intsignal_en,
        c.run_ctl,
        c.run_cfg,
        c.items,
        c.src,
        c.dst,
        c.read,
    ] {
        w.write_u64(v)?;
    }
    w.write_u64(c.pack as u64)?;
    w.write_u64((c.pack >> 64) as u64)?;
    for v in [c.pack_len, c.src_burst, c.dst_burst, c.generation] {
        w.write_u64(v)?;
    }
    Ok(())
}

fn load_channel(r: &mut ChunkReader<'_>) -> Result<Channel> {
    let mut c = Channel::RESET;
    for v in [
        &mut c.sar,
        &mut c.dar,
        &mut c.block_ts,
        &mut c.ctl,
        &mut c.cfg,
        &mut c.llp,
        &mut c.swhssrc,
        &mut c.swhsdst,
        &mut c.axi_id,
        &mut c.axi_qos,
        &mut c.intstatus_en,
        &mut c.intstatus,
        &mut c.intsignal_en,
        &mut c.run_ctl,
        &mut c.run_cfg,
        &mut c.items,
        &mut c.src,
        &mut c.dst,
        &mut c.read,
    ] {
        *v = r.read_u64()?;
    }
    let low = r.read_u64()?;
    let high = r.read_u64()?;
    c.pack = u128::from(low) | (u128::from(high) << 64);
    for v in [
        &mut c.pack_len,
        &mut c.src_burst,
        &mut c.dst_burst,
        &mut c.generation,
    ] {
        *v = r.read_u64()?;
    }
    c.block_ts &= BLOCK_TS_MASK;
    if c.pack_len > PACK_BYTES || c.items > BLOCK_TS_MASK + 1 {
        return Err(Error::State(String::from(
            "a K210 DMA channel holding more than it can",
        )));
    }
    Ok(c)
}

impl Device for Dmac {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `bind` takes the space and a `map` statement
        // places the registers.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_registers();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.shared.state.lock();
        w.write_u64(state.cfg)?;
        w.write_u8(state.enabled)?;
        w.write_u8(state.suspended)?;
        w.write_u64(state.com_intstatus_en)?;
        w.write_u64(state.com_intsignal_en)?;
        for c in &state.ch {
            save_channel(w, c)?;
        }
        w.write_u8(state.last)?;
        w.write_u64(self.shared.tick.load(Ordering::Relaxed))?;
        w.write_u64(self.shared.hold.load(Ordering::Relaxed))
        // The request levels are not saved: a load is followed by every net
        // being announced again, which is the peripherals saying what they
        // hold.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::RESET;
        state.cfg = r.read_u64()? & (CFG_DMAC_EN | CFG_INT_EN);
        let mask = (1u8 << CHANNELS) - 1;
        state.enabled = r.read_u8()? & mask;
        state.suspended = r.read_u8()? & mask;
        state.com_intstatus_en = r.read_u64()? & COM_INT_MASK;
        state.com_intsignal_en = r.read_u64()? & COM_INT_MASK;
        for c in &mut state.ch {
            *c = load_channel(r)?;
        }
        state.last = r.read_u8()? % CHANNELS as u8;
        let tick = r.read_u64()?;
        let hold = r.read_u64()?;
        self.shared.tick.store(tick, Ordering::Relaxed);
        self.shared.hold.store(hold, Ordering::Relaxed);
        {
            let mut held = self.shared.state.lock();
            *held = state;
            // A request standing at the save is answered a tick after the
            // load, which is at worst a tick early.
            self.shared.standing.store(0, Ordering::Relaxed);
            self.shared.republish(&held, tick);
        }
        self.shared.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(n) = validate::port_index(port, IRQ_PREFIX, CHANNELS as u32) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("the K210 DMAC drives `{IRQ_PREFIX}0`…`{IRQ_PREFIX}5`"),
            });
        };
        self.shared.irqs.lock()[n as usize] = Some(source);
        self.shared.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if validate::port_index(port, IRQ_PREFIX, CHANNELS as u32).is_some() {
            self.shared.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let index = validate::port_index(port, REQ_PREFIX, CHANNELS as u32)? as usize;
        let pin = Arc::new(ReqPin {
            shared: Arc::clone(&self.shared),
            index,
            drivers: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn is_lazy(&self) -> bool {
        // And not a runnable: `rp.dma`'s module docs say why.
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
        // So that an enable can be placed where its writer stands.
        handle.read_at_readers();
        self.shared.lazy.attach(handle);
    }
}

/// The machine layer's half: a DMA controller is a bus master.
impl Instance for Dmac {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "a DMA controller masters the bus it transfers across: add `space = mem` to the \
                 object that declares it",
            ),
        })?;
        self.attach_bus(space, ctx.requester());
        Ok(())
    }
}

/// The `k210.dmac` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Kendryte K210 DMAC: a six-channel DW_axi_dmac mastering the bus an item a tick, \
              memory or handshaked peripheral on either side, block and transfer-done \
              interrupts",
    properties: &[],
    construct: |props| Ok(Box::new(Dmac::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Dmac::new(props)?)))
}

/// What the validator should know about `k210.dmac`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .port_bank(REQ_PREFIX, PortDir::In, CHANNELS as u32)
            .port_bank(IRQ_PREFIX, PortDir::Out, CHANNELS as u32),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::spi::{ChipSelect, SpiBus};
    use crate::core::space::RamStore;
    use crate::core::wire::{Wire, WireIdAllocator};
    use crate::dev::k210::spi::Spi;
    use crate::dev::k210::spi::tests::{self as spi_tests, Event, Rec, TMOD_TX, watch};

    const RAM: u64 = 0x8000_0000;
    const RAM_LEN: u64 = 0x1_0000;
    const DMAC_BASE: u64 = 0x5000_0000;
    const SPI_BASE: u64 = 0x5200_0000;

    // `dmac.h` enumerations.
    const MSIZE_1: u64 = 0;
    const MSIZE_4: u64 = 1;
    const WIDTH_8: u64 = 0;
    const WIDTH_32: u64 = 2;
    const INCREMENT: u64 = 0;
    const NOCHANGE: u64 = 1;

    // The SPI registers the SDK's DMA paths touch.
    const SPI_CTRLR1: u64 = 0x04;
    const SPI_SSIENR: u64 = 0x08;
    const SPI_SER: u64 = 0x10;
    const SPI_SR: u64 = 0x28;
    const SPI_DMACR: u64 = 0x4c;
    const SPI_DR0: u64 = 0x60;

    const fn ch(n: u64, reg: u64) -> u64 {
        CH_BASE + n * CH_STRIDE + reg
    }

    struct Rig {
        dmac: Dmac,
        space: Arc<AddressSpace>,
    }

    impl Rig {
        fn new() -> Rig {
            let dmac = Dmac::default();
            let space = Arc::new(AddressSpace::new("mem", 32));
            {
                let mut topo = space.topology();
                topo.map(
                    Arc::new(Region::ram("ram", Arc::new(RamStore::new(RAM_LEN)))),
                    RAM,
                )
                .unwrap();
                topo.map(dmac.region("").unwrap(), DMAC_BASE).unwrap();
            }
            dmac.attach_bus(&space, RequesterId::ANONYMOUS);
            Rig { dmac, space }
        }

        fn w(&self, offset: u64, value: u64) {
            Regs(Arc::clone(&self.dmac.shared))
                .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        }

        fn r(&self, offset: u64) -> u64 {
            let mut b = [0u8; 8];
            Regs(Arc::clone(&self.dmac.shared))
                .read(offset, &mut b, MemAttrs::DEFAULT)
                .unwrap();
            u64::from_le_bytes(b)
        }

        fn fill(&self, addr: u64, bytes: &[u8]) {
            self.space
                .write_bytes(addr, bytes, MemAttrs::DEFAULT)
                .unwrap();
        }

        fn bytes(&self, addr: u64, len: usize) -> Vec<u8> {
            let mut out = vec![0; len];
            self.space
                .read_bytes(addr, &mut out, MemAttrs::DEFAULT)
                .unwrap();
            out
        }

        fn words(&self, addr: u64, n: usize) -> Vec<u32> {
            self.bytes(addr, n * 4)
                .chunks(4)
                .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
                .collect()
        }

        fn tick(&self, ticks: u64) {
            let now = Device::current_tick(&self.dmac);
            Device::advance_to(&self.dmac, now + ticks);
        }

        /// `dmac_init`.
        fn init(&self) {
            self.w(RESET, 1);
            assert_eq!(self.r(RESET), 0);
            self.w(COM_INTCLEAR, 0x10f);
            self.w(CFG, 0);
            let chen = self.r(CHEN);
            self.w(CHEN, chen & !0xf);
            for n in 0..CHANNELS as u64 {
                self.w(ch(n, INTSTATUS_EN), 0);
            }
            self.w(CFG, CFG_DMAC_EN | CFG_INT_EN);
        }

        /// `dmac_set_single_mode`, with `is_memory` decided by the RAM's
        /// range as the SDK decides it.
        #[allow(clippy::too_many_arguments)]
        fn single(
            &self,
            n: u64,
            src: u64,
            dst: u64,
            sinc: u64,
            dinc: u64,
            msize: u64,
            width: u64,
            len: u64,
        ) {
            self.w(ch(n, INTCLEAR), 0xffff_ffff);
            let chen = self.r(CHEN);
            self.w(CHEN, (chen & !(1 << n)) | (1 << (8 + n)));
            let mem = |a: u64| (RAM..RAM + RAM_LEN).contains(&a);
            let tt_fc = match (mem(src), mem(dst)) {
                (false, false) => 3,
                (true, false) => 1,
                (false, true) => 2,
                (true, true) => 0,
            };
            let mut cfg = self.r(ch(n, CH_CFG));
            cfg &= !((7 << 32) | (3 << 35) | (0xf << 39) | (0xf << 44) | 0xf);
            cfg |= tt_fc << 32;
            cfg |= u64::from(mem(src)) << 35 | u64::from(mem(dst)) << 36;
            cfg |= n << 39 | n << 44;
            self.w(ch(n, CH_CFG), cfg);
            self.w(ch(n, SAR), src);
            self.w(ch(n, DAR), dst);
            let mut ctl = self.r(ch(n, CTL));
            ctl &= !0x3f_ff55;
            ctl |= 1 << 2; // DMS = master 2
            ctl |= sinc << 4 | dinc << 6;
            ctl |= width << 8 | width << 11;
            ctl |= msize << 14 | msize << 18;
            self.w(ch(n, CTL), ctl);
            self.w(ch(n, BLOCK_TS), len - 1);
            let cfg = self.r(CFG);
            self.w(CFG, cfg | CFG_DMAC_EN | CFG_INT_EN);
            let chen = self.r(CHEN);
            self.w(CHEN, chen | (1 << n) | (1 << (8 + n)));
        }

        fn busy(&self, n: u64) -> bool {
            self.r(CHEN) & (1 << n) != 0
        }
    }

    #[test]
    fn reset_values() {
        let rig = Rig::new();
        assert_eq!(rig.r(ID), 0);
        assert_eq!(rig.r(COMPVER), COMPVER_VALUE);
        for reg in [
            CFG,
            CHEN,
            INTSTATUS,
            COM_INTSTATUS_EN,
            COM_INTSIGNAL_EN,
            COM_INTSTATUS,
        ] {
            assert_eq!(rig.r(reg), 0, "{reg:#x}");
        }
        for n in 0..CHANNELS as u64 {
            for reg in [
                SAR,
                DAR,
                BLOCK_TS,
                CTL,
                CH_CFG,
                LLP,
                STATUS,
                INTSTATUS_EN,
                CH_INTSTATUS,
            ] {
                assert_eq!(rig.r(ch(n, reg)), 0);
            }
            assert_eq!(rig.r(ch(n, INTSIGNAL_EN)), u64::MAX);
        }
        // A 32-bit read of half a register.
        let mut half = [0u8; 4];
        Regs(Arc::clone(&rig.dmac.shared))
            .read(COMPVER, &mut half, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(u32::from_le_bytes(half), COMPVER_VALUE as u32);
    }

    #[test]
    fn memory_to_memory_takes_an_item_a_tick_and_interrupts() {
        let rig = Rig::new();
        let (_w, irq) = watch(&rig.dmac, "irq2");
        rig.init();
        let data: Vec<u8> = (0..64u8).collect();
        rig.fill(RAM, &data);
        rig.w(ch(2, INTSTATUS_EN), DMA_TFR_DONE);
        rig.single(
            2,
            RAM,
            RAM + 0x100,
            INCREMENT,
            INCREMENT,
            MSIZE_4,
            WIDTH_32,
            16,
        );
        assert!(rig.busy(2));
        assert_eq!(Device::next_event_tick(&rig.dmac), Some(16));
        rig.tick(15);
        assert!(rig.busy(2));
        assert_eq!(rig.r(ch(2, STATUS)), 15);
        assert!(!irq.high());
        rig.tick(1);
        assert!(!rig.busy(2), "`dmac_wait_done` returns");
        assert_eq!(rig.bytes(RAM + 0x100, 64), data);
        assert_eq!(rig.r(ch(2, CH_INTSTATUS)), DMA_TFR_DONE);
        assert_eq!(rig.r(INTSTATUS), 1 << 2);
        assert!(irq.high());
        rig.w(ch(2, INTCLEAR), 0xffff_ffff);
        assert!(!irq.high());
        assert_eq!(Device::next_event_tick(&rig.dmac), None);
    }

    #[test]
    fn widths_pack_and_a_fixed_source_fills() {
        let rig = Rig::new();
        rig.init();
        rig.fill(RAM, &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]);
        // Bytes in, words out.
        rig.single(
            0,
            RAM,
            RAM + 0x40,
            INCREMENT,
            INCREMENT,
            MSIZE_1,
            WIDTH_8,
            8,
        );
        let mut ctl = rig.r(ch(0, CTL));
        rig.w(CHEN, 1 << 8);
        ctl = (ctl & !(7 << 11)) | (WIDTH_32 << 11);
        rig.w(ch(0, CTL), ctl);
        rig.w(CHEN, (1 << 8) | 1);
        rig.tick(8);
        assert!(!rig.busy(0));
        assert_eq!(rig.words(RAM + 0x40, 2), [0x4433_2211, 0x8877_6655]);
        // A fixed source is `memset`.
        rig.single(
            1,
            RAM + 4,
            RAM + 0x80,
            NOCHANGE,
            INCREMENT,
            MSIZE_1,
            WIDTH_32,
            4,
        );
        rig.tick(4);
        assert_eq!(rig.words(RAM + 0x80, 4), [0x8877_6655; 4]);
    }

    #[test]
    fn a_bus_error_stops_the_channel() {
        let rig = Rig::new();
        rig.init();
        rig.w(ch(3, INTSTATUS_EN), u64::MAX);
        rig.single(
            3,
            0x1000_0000,
            RAM,
            INCREMENT,
            INCREMENT,
            MSIZE_1,
            WIDTH_32,
            4,
        );
        // The SDK would call the source a peripheral and wait for its
        // request; make it memory-to-memory.
        rig.w(CHEN, 1 << 11);
        let cfg = rig.r(ch(3, CH_CFG));
        rig.w(ch(3, CH_CFG), cfg & !(7 << 32));
        rig.w(ch(3, INTCLEAR), u64::MAX);
        rig.w(CHEN, (1 << 11) | (1 << 3));
        rig.tick(4);
        assert_eq!(rig.r(ch(3, CH_INTSTATUS)), SRC_DEC_ERR);
        assert!(!rig.busy(3));
    }

    #[test]
    fn chen_moves_only_with_its_write_enables() {
        let rig = Rig::new();
        rig.init();
        rig.w(ch(1, INTSTATUS_EN), u64::MAX);
        rig.single(
            1,
            RAM,
            RAM + 0x100,
            INCREMENT,
            INCREMENT,
            MSIZE_1,
            WIDTH_32,
            100,
        );
        // `dmac_check_channel_busy` writes back what it read: no change.
        let chen = rig.r(CHEN);
        rig.w(CHEN, chen & !(1 << 1));
        assert!(rig.busy(1));
        // Suspend: nothing moves.
        rig.w(CHEN, (1 << 17) | (1 << 25));
        assert_eq!(rig.r(CHEN), (1 << 1) | (1 << 17));
        rig.tick(50);
        assert_eq!(rig.r(ch(1, STATUS)), 0);
        assert_eq!(rig.r(ch(1, CH_INTSTATUS)), CH_SUSPENDED);
        rig.w(CHEN, 1 << 25);
        rig.tick(10);
        assert_eq!(rig.r(ch(1, STATUS)), 10);
        // Abort.
        rig.w(CHEN, (1 << 33) | (1 << 41));
        assert!(!rig.busy(1));
        assert_eq!(rig.r(ch(1, CH_INTSTATUS)) & CH_ABORTED, CH_ABORTED);
        assert_eq!(rig.r(CHEN) >> 32, 0, "the abort bit reads zero");
    }

    #[test]
    fn debug_reads_are_plain_and_debug_writes_are_refused() {
        let rig = Rig::new();
        let regs = Regs(Arc::clone(&rig.dmac.shared));
        assert_eq!(
            regs.write(CFG, &[1; 8], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        let mut b = [0u8; 8];
        regs.read(ch(0, INTSIGNAL_EN), &mut b, MemAttrs::DEBUG)
            .unwrap();
        assert_eq!(u64::from_le_bytes(b), u64::MAX);
        assert_eq!(rig.r(CFG), 0);
    }

    /// A DMAC and an SPI on one bus, the SPI's request wired to `req{n}`.
    struct Board {
        rig: Rig,
        spi: Spi,
        rec: Arc<Rec>,
        _wires: Vec<Arc<Wire>>,
    }

    impl Board {
        fn new(index: u32, wires: &[(&str, usize)]) -> Board {
            let rig = Rig::new();
            let bus = Arc::new(SpiBus::new());
            let rec = Rec::new(8);
            bus.attach(
                ChipSelect(0),
                Arc::clone(&rec) as Arc<dyn crate::bus::spi::SpiSlave>,
            )
            .unwrap();
            let spi = Spi::with_bus(bus, index);
            rig.space
                .topology()
                .map(spi.region("").unwrap(), SPI_BASE)
                .unwrap();
            let ids = WireIdAllocator::new();
            let mut kept = Vec::new();
            for (port, n) in wires {
                let id = ids.alloc();
                let pin = rig.dmac.sink(&format!("req{n}"), &[id]).unwrap();
                let wire = Wire::builder()
                    .source(id)
                    .sink(pin.sink, pin.line)
                    .build_shared();
                spi.connect(port, WireSource::new(Arc::clone(&wire), id))
                    .unwrap();
                kept.push(wire);
            }
            Board {
                rig,
                spi,
                rec,
                _wires: kept,
            }
        }

        /// Both devices on one clock, a tick at a time.
        fn run(&self, ticks: u64) {
            for _ in 0..ticks {
                let t = Device::current_tick(&self.spi) + 1;
                Device::advance_to(&self.spi, t);
                Device::advance_to(&self.rig.dmac, t);
            }
        }

        fn spi_w(&self, reg: u64, value: u32) {
            spi_tests::wr(&self.spi, reg, value);
        }

        fn spi_r(&self, reg: u64) -> u32 {
            spi_tests::rd(&self.spi, reg)
        }
    }

    #[test]
    fn spi_send_data_normal_dma_feeds_the_tx_fifo() {
        let b = Board::new(0, &[("tx-req", 4)]);
        b.rig.init();
        spi_tests::init(&b.spi, 0, 8, TMOD_TX, 2);
        // Forty bytes, one to a word, as `spi_send_data_normal_dma` copies
        // a byte buffer for SPI_TRANS_CHAR.
        let data: Vec<u8> = (0..40u8).map(|i| i.wrapping_mul(37)).collect();
        let words: Vec<u8> = data
            .iter()
            .flat_map(|b| u32::from(*b).to_le_bytes())
            .collect();
        b.rig.fill(RAM, &words);
        b.spi_w(SPI_DMACR, 0x2);
        b.spi_w(SPI_SSIENR, 1);
        b.rig.single(
            4,
            RAM,
            SPI_BASE + SPI_DR0,
            INCREMENT,
            NOCHANGE,
            MSIZE_4,
            WIDTH_32,
            40,
        );
        b.spi_w(SPI_SER, 1);
        let mut spins = 0;
        while b.rig.busy(4) {
            b.run(1);
            spins += 1;
            assert!(spins < 10_000, "the channel finishes");
        }
        while b.spi_r(SPI_SR) & 0x05 != 0x04 {
            b.run(1);
            spins += 1;
        }
        b.spi_w(SPI_SER, 0);
        b.spi_w(SPI_SSIENR, 0);
        let log = b.rec.take();
        assert_eq!(log.first(), Some(&Event::Select(true)));
        assert_eq!(log.last(), Some(&Event::Select(false)));
        let sent: Vec<u8> = log
            .iter()
            .filter_map(|e| match e {
                Event::Word(w, ..) => Some(*w as u8),
                Event::Select(_) => None,
            })
            .collect();
        assert_eq!(sent, data);
        assert_eq!(
            log.iter().filter(|e| matches!(e, Event::Select(_))).count(),
            2,
            "the DMA kept the FIFO fed: one frame"
        );
        // Forty frames of sixteen ticks back to back, give or take the
        // first burst.
        assert!(spins >= 39 * 16, "{spins}");
    }

    #[test]
    fn an_eeprom_read_with_dma_on_both_sides() {
        // `spi_receive_data_standard_dma` on SPI3: four command words out on
        // channel 0, sixteen frames in on channel 1.
        let b = Board::new(3, &[("tx-req", 0), ("rx-req", 1)]);
        b.rig.init();
        spi_tests::init(&b.spi, 0, 8, 3, 2);
        let cmd: Vec<u8> = [0x03u32, 0x00, 0x10, 0x00]
            .iter()
            .flat_map(|w| w.to_le_bytes())
            .collect();
        b.rig.fill(RAM, &cmd);
        b.spi_w(SPI_CTRLR1, 16 - 1);
        b.spi_w(SPI_DMACR, 0x3);
        b.spi_w(SPI_SSIENR, 1);
        b.rig.single(
            1,
            SPI_BASE + SPI_DR0,
            RAM + 0x100,
            NOCHANGE,
            INCREMENT,
            MSIZE_1,
            WIDTH_32,
            16,
        );
        b.rig.single(
            0,
            RAM,
            SPI_BASE + SPI_DR0,
            INCREMENT,
            NOCHANGE,
            MSIZE_4,
            WIDTH_32,
            4,
        );
        // The command is in the FIFO before `ser` starts the transfer.
        b.run(8);
        b.spi_w(SPI_SER, 1);
        let mut spins = 0;
        while b.rig.busy(0) || b.rig.busy(1) {
            b.run(1);
            spins += 1;
            assert!(spins < 10_000, "both channels finish");
        }
        b.spi_w(SPI_SER, 0);
        b.spi_w(SPI_SSIENR, 0);
        assert_eq!(
            b.rec.words()[..4],
            [0x03, 0x00, 0x10, 0x00],
            "the command went first"
        );
        let want: Vec<u32> = (0x44..0x54).collect();
        assert_eq!(b.rig.words(RAM + 0x100, 16), want);
    }

    #[test]
    fn a_snapshot_round_trips_mid_transfer() {
        let saved = Rig::new();
        saved.init();
        let data: Vec<u8> = (0..=255u8).collect();
        saved.fill(RAM, &data);
        saved.w(ch(5, INTSTATUS_EN), u64::MAX);
        // Bytes packed into words, so the round trip carries a part-filled
        // pack.
        saved.single(
            5,
            RAM,
            RAM + 0x400,
            INCREMENT,
            INCREMENT,
            MSIZE_1,
            WIDTH_8,
            256,
        );
        saved.w(CHEN, 1 << 13);
        let ctl = saved.r(ch(5, CTL));
        saved.w(ch(5, CTL), (ctl & !(7 << 11)) | (WIDTH_32 << 11));
        saved.w(CHEN, (1 << 13) | (1 << 5));
        saved.tick(101);
        let restored = Rig::new();
        restored.fill(RAM, &data);
        restored.fill(RAM + 0x400, &saved.bytes(RAM + 0x400, 256));
        crate::dev::k210::round_trip(&saved.dmac, &restored.dmac);
        let before = *saved.dmac.shared.state.lock();
        let after = *restored.dmac.shared.state.lock();
        assert_eq!(before, after, "identical state");
        assert_eq!(before.ch[5].pack_len, 1);
        assert_eq!(
            Device::next_event_tick(&restored.dmac),
            Device::next_event_tick(&saved.dmac)
        );
        for rig in [&saved, &restored] {
            rig.tick(200);
            assert!(!rig.busy(5));
            assert_eq!(rig.bytes(RAM + 0x400, 256), data);
        }
        Device::reset(&restored.dmac, ResetKind::Cold);
        assert_eq!(restored.r(CFG), 0);
        assert_eq!(restored.r(ch(5, CH_INTSTATUS)), 0);
    }
}
