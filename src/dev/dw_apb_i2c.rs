//! The Synopsys DesignWare `DW_apb_i2c` controller, shared by the SoCs that
//! carry it.
//!
//! The RP2350's `I2C0`/`I2C1` (`rp.i2c`) and the
//! K210's `I2C0`–`I2C2` (`k210.i2c`) are the same
//! IP in two configurations. This module is the controller itself — the
//! command FIFO, the timed bus transactions on [`crate::bus::i2c`], the
//! transmit aborts, the interrupt and DMA-request levels, the slave, and on
//! observed lines the bit-level waveform — and each chip's class is what is
//! around it: the address decode, the pins, the reset line. The behaviour
//! is documented once, on `rp.i2c`, whose module docs this was written
//! against and remain the reference.
//!
//! # What a configuration chooses ([`Config`])
//!
//! The databook's synthesis parameters that the two chips set differently:
//! the FIFO depth (`IC_TX_BUFFER_DEPTH`/`IC_RX_BUFFER_DEPTH`), whether an
//! empty transmit FIFO holds the bus (`IC_EMPTYFIFO_HOLD_MASTER_EN` — the
//! `STOP` and `RESTART` bits of `IC_DATA_CMD` exist only with it, and
//! without it the master ends a transfer with a STOP when the FIFO runs
//! dry), where the ten-bit master flag lives (`IC_CON` bit 4, or `IC_TAR`
//! bit 12 with `I2C_DYNAMIC_TAR_UPDATE`), the fastest speed
//! (`IC_MAX_SPEED_MODE`), which registers are absent, the reset value of
//! `IC_CON`, and the component registers.
//!
//! The pins are reached through [`Lines`], which a chip with pins
//! implements; without them the controller is always connected to its
//! named bus.
//!
//! Sources: Synopsys DW_apb_i2c Databook v1.08a (owner-supplied) and the
//! RP2350 datasheet §12.2, as `rp.i2c` cites them; the Kendryte standalone
//! SDK `i2c.h` for the K210's configuration. No emulator source of any
//! licence was consulted.

// The pin-level half (edges, filters, the waveform, the slave) is reached
// only through a class with pins; a build with just the K210's has none.
#![cfg_attr(not(feature = "dev-rp2350"), allow(dead_code))]

use alloc::collections::VecDeque;
use alloc::string::ToString;
use alloc::sync::Arc;
use core::fmt;

use crate::bus::i2c::{
    Ack, Address, BYTE_HALF_PERIODS, Direction, GENERAL_CALL, I2cBus, START_HALF_PERIODS,
    STOP_HALF_PERIODS, Transaction,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::sched::LazyLink;
use crate::core::space::{MemAttrs, MemResult};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireSource};

/// A chip's choice of the `DW_apb_i2c` synthesis parameters (module docs).
#[derive(Debug, PartialEq, Eq)]
pub(crate) struct Config {
    /// Entries in each FIFO.
    pub(crate) depth: usize,
    /// `IC_EMPTYFIFO_HOLD_MASTER_EN`: an empty TX FIFO holds the bus, and
    /// `IC_DATA_CMD` has `STOP` and `RESTART`.
    pub(crate) hold_on_empty: bool,
    /// `I2C_DYNAMIC_TAR_UPDATE`: the ten-bit master flag is `IC_TAR` bit 12,
    /// not `IC_CON` bit 4.
    pub(crate) tar_10bit: bool,
    /// `IC_MAX_SPEED_MODE`: 1 standard, 2 fast (or fast-mode plus).
    pub(crate) max_speed: u32,
    /// The `IC_CON` bits that exist.
    pub(crate) con_mask: u32,
    /// `IC_CON`'s reset value.
    pub(crate) con_reset: u32,
    /// The interrupt bits that exist (`RESTART_DET` is a later addition).
    pub(crate) int_mask: u32,
    /// Offsets that read zero and ignore writes on this configuration.
    pub(crate) holes: &'static [u64],
    /// `IC_COMP_PARAM_1`, `IC_COMP_VERSION`, `IC_COMP_TYPE`.
    pub(crate) comp_param_1: u32,
    pub(crate) comp_version: u32,
    pub(crate) comp_type: u32,
}

impl Config {
    /// The bits of an `IC_DATA_CMD` write that are kept.
    pub(crate) fn cmd_mask(&self) -> u16 {
        if self.hold_on_empty { 0x7ff } else { 0x1ff }
    }

    /// The bits of `IC_TAR` that exist.
    pub(crate) fn tar_mask(&self) -> u32 {
        if self.tar_10bit { 0x1fff } else { 0xfff }
    }
}

/// What a chip's pins are to the controller: SCL and SDA as the pads see
/// them, whether anybody watches them edge by edge, and the controller's
/// own open-drain pulls. `rp.i2c`'s module docs ("The pins", "On the
/// lines") say what each means.
pub(crate) trait Lines: Send + Sync + fmt::Debug {
    /// SCL and SDA: each high when the pins carrying it are.
    fn levels(&self) -> (bool, bool);
    /// Whether a line is observed edge by edge.
    fn observed(&self) -> bool;
    /// The latest instant anybody has said the pins were at.
    fn latest(&self) -> u64;
    /// Say that the lines move at tick `at`.
    fn mark(&self, at: u64);
    /// Where the processor making an access stands on the pins' clock.
    fn now(&self, requester: u32) -> u64;
    /// What this controller pulls low now, SCL and SDA; `None` if it is on
    /// no pins at all.
    fn pulled_low(&self) -> Option<(bool, bool)>;
    /// Pull SCL (`scl`) or SDA low, or let it go.
    fn pull(&self, scl: bool, low: bool);
}

/// `IC_COMP_PARAM_1`.
pub(crate) const IC_COMP_PARAM_1: u64 = 0xf4;

pub(crate) const IC_CON: u64 = 0x00;
pub(crate) const IC_TAR: u64 = 0x04;
pub(crate) const IC_SAR: u64 = 0x08;
pub(crate) const IC_DATA_CMD: u64 = 0x10;
pub(crate) const IC_SS_SCL_HCNT: u64 = 0x14;
pub(crate) const IC_SS_SCL_LCNT: u64 = 0x18;
pub(crate) const IC_FS_SCL_HCNT: u64 = 0x1c;
pub(crate) const IC_FS_SCL_LCNT: u64 = 0x20;
pub(crate) const IC_INTR_STAT: u64 = 0x2c;
pub(crate) const IC_INTR_MASK: u64 = 0x30;
pub(crate) const IC_RAW_INTR_STAT: u64 = 0x34;
pub(crate) const IC_RX_TL: u64 = 0x38;
pub(crate) const IC_TX_TL: u64 = 0x3c;
pub(crate) const IC_CLR_INTR: u64 = 0x40;
pub(crate) const IC_CLR_RX_UNDER: u64 = 0x44;
pub(crate) const IC_CLR_RX_OVER: u64 = 0x48;
pub(crate) const IC_CLR_TX_OVER: u64 = 0x4c;
pub(crate) const IC_CLR_RD_REQ: u64 = 0x50;
pub(crate) const IC_CLR_TX_ABRT: u64 = 0x54;
pub(crate) const IC_CLR_RX_DONE: u64 = 0x58;
pub(crate) const IC_CLR_ACTIVITY: u64 = 0x5c;
pub(crate) const IC_CLR_STOP_DET: u64 = 0x60;
pub(crate) const IC_CLR_START_DET: u64 = 0x64;
pub(crate) const IC_CLR_GEN_CALL: u64 = 0x68;
pub(crate) const IC_ENABLE: u64 = 0x6c;
pub(crate) const IC_STATUS: u64 = 0x70;
pub(crate) const IC_TXFLR: u64 = 0x74;
pub(crate) const IC_RXFLR: u64 = 0x78;
pub(crate) const IC_SDA_HOLD: u64 = 0x7c;
pub(crate) const IC_TX_ABRT_SOURCE: u64 = 0x80;
pub(crate) const IC_SLV_DATA_NACK_ONLY: u64 = 0x84;
pub(crate) const IC_DMA_CR: u64 = 0x88;
pub(crate) const IC_DMA_TDLR: u64 = 0x8c;
pub(crate) const IC_DMA_RDLR: u64 = 0x90;
pub(crate) const IC_SDA_SETUP: u64 = 0x94;
pub(crate) const IC_ACK_GENERAL_CALL: u64 = 0x98;
pub(crate) const IC_ENABLE_STATUS: u64 = 0x9c;
pub(crate) const IC_FS_SPKLEN: u64 = 0xa0;
pub(crate) const IC_CLR_RESTART_DET: u64 = 0xa8;
pub(crate) const IC_COMP_VERSION: u64 = 0xf8;
pub(crate) const IC_COMP_TYPE: u64 = 0xfc;

pub(crate) const CON_MASTER_MODE: u32 = 1 << 0;
pub(crate) const CON_SPEED_SHIFT: u32 = 1;
pub(crate) const CON_10BITADDR_SLAVE: u32 = 1 << 3;
pub(crate) const CON_10BITADDR_MASTER: u32 = 1 << 4;
pub(crate) const CON_RESTART_EN: u32 = 1 << 5;
pub(crate) const CON_SLAVE_DISABLE: u32 = 1 << 6;
pub(crate) const CON_STOP_DET_IFADDRESSED: u32 = 1 << 7;
pub(crate) const CON_RX_FIFO_FULL_HLD: u32 = 1 << 9;
pub(crate) const CON_TX_EMPTY_CTRL: u32 = 1 << 8;
/// `IC_CON.SPEED`: 1 standard, 2 fast or fast-mode plus, 3 high.
pub(crate) const CON_SPEED_MASK: u32 = 3 << CON_SPEED_SHIFT;
/// The least `*_HCNT` and `*_LCNT` hold: a smaller write becomes this.
pub(crate) const HCNT_MIN: u32 = 6;
pub(crate) const LCNT_MIN: u32 = 8;

pub(crate) const TAR_GC_OR_START: u32 = 1 << 10;
pub(crate) const TAR_SPECIAL: u32 = 1 << 11;
/// `IC_10BITADDR_MASTER` in `IC_TAR`, with dynamic `IC_TAR` update.
pub(crate) const TAR_10BITADDR_MASTER: u32 = 1 << 12;

pub(crate) const CMD_READ: u16 = 1 << 8;
pub(crate) const CMD_STOP: u16 = 1 << 9;
pub(crate) const CMD_RESTART: u16 = 1 << 10;
/// `IC_DATA_CMD.FIRST_DATA_BYTE`, on the read side.
pub(crate) const DATA_FIRST: u16 = 1 << 11;

pub(crate) const INT_RX_UNDER: u32 = 1 << 0;
pub(crate) const INT_RX_OVER: u32 = 1 << 1;
pub(crate) const INT_RX_FULL: u32 = 1 << 2;
pub(crate) const INT_TX_OVER: u32 = 1 << 3;
pub(crate) const INT_TX_EMPTY: u32 = 1 << 4;
pub(crate) const INT_RD_REQ: u32 = 1 << 5;
pub(crate) const INT_TX_ABRT: u32 = 1 << 6;
pub(crate) const INT_RX_DONE: u32 = 1 << 7;
pub(crate) const INT_ACTIVITY: u32 = 1 << 8;
pub(crate) const INT_STOP_DET: u32 = 1 << 9;
pub(crate) const INT_START_DET: u32 = 1 << 10;
pub(crate) const INT_GEN_CALL: u32 = 1 << 11;
pub(crate) const INT_RESTART_DET: u32 = 1 << 12;
pub(crate) const INT_MASK: u32 = 0x1fff;
/// The bits that latch until software clears them; `RX_FULL` and `TX_EMPTY`
/// are levels.
pub(crate) const INT_LATCHED: u32 = INT_MASK & !(INT_RX_FULL | INT_TX_EMPTY);
/// What `ic_en` falling clears — once the block, disabled, has gone idle
/// (`IC_RAW_INTR_STAT`: each of these "keeps its level until the master or
/// slave state machines go into idle"; `GEN_CALL` "stays set until ...
/// disabling").
pub(crate) const INT_CLEARED_BY_DISABLE: u32 =
    INT_RX_UNDER | INT_RX_OVER | INT_TX_OVER | INT_ACTIVITY | INT_GEN_CALL;
pub(crate) const INTR_MASK_RESET: u32 = 0x8ff;

pub(crate) const ENABLE_ENABLE: u32 = 1 << 0;
pub(crate) const ENABLE_ABORT: u32 = 1 << 1;
pub(crate) const ENABLE_TX_CMD_BLOCK: u32 = 1 << 2;

pub(crate) const STATUS_ACTIVITY: u32 = 1 << 0;
pub(crate) const STATUS_TFNF: u32 = 1 << 1;
pub(crate) const STATUS_TFE: u32 = 1 << 2;
pub(crate) const STATUS_RFNE: u32 = 1 << 3;
pub(crate) const STATUS_RFF: u32 = 1 << 4;
pub(crate) const STATUS_MST_ACTIVITY: u32 = 1 << 5;
pub(crate) const STATUS_SLV_ACTIVITY: u32 = 1 << 6;

pub(crate) const ENSTAT_SLV_DISABLED_WHILE_BUSY: u32 = 1 << 1;
pub(crate) const ENSTAT_SLV_RX_DATA_LOST: u32 = 1 << 2;

pub(crate) const ABRT_7B_ADDR_NOACK: u32 = 1 << 0;
pub(crate) const ABRT_10ADDR1_NOACK: u32 = 1 << 1;
pub(crate) const ABRT_10ADDR2_NOACK: u32 = 1 << 2;
pub(crate) const ABRT_TXDATA_NOACK: u32 = 1 << 3;
pub(crate) const ABRT_GCALL_NOACK: u32 = 1 << 4;
pub(crate) const ABRT_GCALL_READ: u32 = 1 << 5;
pub(crate) const ABRT_SBYTE_ACKDET: u32 = 1 << 7;
pub(crate) const ABRT_SBYTE_NORSTRT: u32 = 1 << 9;
pub(crate) const ABRT_10B_RD_NORSTRT: u32 = 1 << 10;
pub(crate) const ABRT_ARB_LOST: u32 = 1 << 12;
pub(crate) const ABRT_SLVFLUSH_TXFIFO: u32 = 1 << 13;
pub(crate) const ABRT_SLV_ARBLOST: u32 = 1 << 14;
pub(crate) const ABRT_SLVRD_INTX: u32 = 1 << 15;
pub(crate) const ABRT_USER_ABRT: u32 = 1 << 16;
pub(crate) const ABRT_FLUSH_CNT_SHIFT: u32 = 23;
/// Everything in `IC_TX_ABRT_SOURCE` but `TX_FLUSH_CNT`.
pub(crate) const ABRT_SOURCES: u32 = 0x1_ffff;

pub(crate) const DMA_RDMAE: u32 = 1 << 0;
pub(crate) const DMA_TDMAE: u32 = 1 << 1;

/// [`State::wire_step`] changed what the master drives.
pub(crate) const WIRE_DROVE: u8 = 1;
/// [`State::wire_step`] ended the command in an abort.
pub(crate) const WIRE_ABORTED: u8 = 2;

/// "No deadline".
pub(crate) const NEVER: u64 = u64::MAX;

/// What a command did on the bus, to be shown in the registers when its time
/// has passed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) struct Outcome {
    /// The byte a read command received.
    pub(crate) rx: Option<u8>,
    /// `IC_TX_ABRT_SOURCE` bits, if it aborted.
    pub(crate) abort: u32,
    /// A STOP was issued at some point.
    pub(crate) stop_det: bool,
    /// The transaction is still open afterwards.
    pub(crate) open: bool,
    /// The direction the transaction was left in.
    pub(crate) read: bool,
}

/// A command on the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Flight {
    /// When it began.
    pub(crate) start: u64,
    /// When it ends; [`NEVER`] until the bus has been asked.
    pub(crate) done_at: u64,
    pub(crate) outcome: Option<Outcome>,
    /// The command as SCL and SDA edges, while the lines are observed: it
    /// then ends when the pins say so.
    pub(crate) wire: Option<Wire>,
}

/// One thing a master does on the lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Item {
    /// A START, or a repeated one if the master holds the clock.
    Start,
    /// A STOP.
    Stop,
    /// Eight bits out and the acknowledge in. `ack` is whether a target on
    /// the named bus acknowledges — it then pulls SDA low in the ninth slot
    /// — and `nack` the abort source if nobody does.
    Tx { byte: u8, ack: bool, nack: u32 },
    /// Eight bits in and the acknowledge out. `byte` is what a target on
    /// the named bus sends (`0xff`, the pull-up, for none) and `ack` whether
    /// the master acknowledges. `wait`: the command has no STOP, so whether
    /// to acknowledge depends on the command after it — if there is none
    /// yet, the master holds SCL low after the eighth bit until there is
    /// (§12.2.7.1, Figure 82).
    Rx { byte: u8, ack: bool, wait: bool },
}

/// The most [`Item`]s one command stands for: a START and the START byte,
/// a ten-bit read's (repeated) START, two address bytes, repeated START and
/// third address byte, the data byte, a STOP. (A STOP in place of a
/// repeated START needs `IC_RESTART_EN` clear, which the START byte and a
/// ten-bit read refuse.)
pub(crate) const MAX_ITEMS: usize = 10;

/// The START byte (§12.2.6.4): seven zeros and a one, which no hardware
/// receiver acknowledges.
pub(crate) const START_BYTE: u8 = 0x01;

/// Phases of an [`Item`] on the lines, in order. Every item begins with the
/// clock held low: put SDA where it belongs, release SCL, wait for it to be
/// high — another master's low time or a slave stretching may keep it down —
/// and then do what the item is for.
pub(crate) const PH_SDA: u8 = 0;
pub(crate) const PH_RELEASE: u8 = 1;
pub(crate) const PH_HIGH: u8 = 2;
pub(crate) const PH_ACT: u8 = 3;
pub(crate) const PH_END: u8 = 4;
/// Holding SCL low before a received byte's acknowledge, the TX FIFO empty.
pub(crate) const PH_HOLD: u8 = 5;

/// A command being played on SCL and SDA.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Wire {
    pub(crate) items: [Item; MAX_ITEMS],
    pub(crate) len: u8,
    pub(crate) idx: u8,
    pub(crate) phase: u8,
    /// The bit slot of a byte item, 0 to 8.
    pub(crate) bit: u8,
    /// The bits a receive has sampled.
    pub(crate) shift: u8,
    pub(crate) acked: bool,
    /// The tick the phase is due on; [`NEVER`] while waiting for SCL.
    pub(crate) at: u64,
    pub(crate) out: Outcome,
}

impl Wire {
    pub(crate) fn push(&mut self, item: Item) {
        if usize::from(self.len) < MAX_ITEMS {
            self.items[usize::from(self.len)] = item;
            self.len += 1;
        }
    }

    /// Go on to the next item, due at `at`.
    pub(crate) fn next(&mut self, at: u64) {
        self.idx += 1;
        self.phase = PH_SDA;
        self.bit = 0;
        self.shift = 0;
        self.at = at;
    }
}

/// Where the slave's state machine is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum SlavePhase {
    /// The bus is free.
    Idle = 0,
    /// A transfer that is somebody else's: wait for a START or a STOP.
    Ignore = 1,
    /// Shifting in an address byte.
    Addr = 2,
    /// Acknowledging it.
    AddrAck = 3,
    /// Shifting in a data byte.
    Rx = 4,
    /// Acknowledging it.
    RxAck = 5,
    /// Shifting out a data byte.
    Tx = 6,
    /// Reading the master's acknowledge.
    TxAck = 7,
}

impl SlavePhase {
    pub(crate) fn from_u8(value: u8) -> SlavePhase {
        match value {
            1 => SlavePhase::Ignore,
            2 => SlavePhase::Addr,
            3 => SlavePhase::AddrAck,
            4 => SlavePhase::Rx,
            5 => SlavePhase::RxAck,
            6 => SlavePhase::Tx,
            7 => SlavePhase::TxAck,
            _ => SlavePhase::Idle,
        }
    }
}

/// Nothing is holding the clock.
pub(crate) const HOLD_NONE: u8 = 0;
/// The clock is held until software supplies a byte to send (`RD_REQ`).
pub(crate) const HOLD_TX: u8 = 1;
/// The clock is held until the RX FIFO has room (`RX_FIFO_FULL_HLD_CTRL`).
pub(crate) const HOLD_RX: u8 = 2;

/// The slave (`IC_CON.IC_SLAVE_DISABLE` clear): what the lines have clocked
/// in and out. It has no clock of its own; every step is an edge on a pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Slave {
    /// SCL and SDA as last seen.
    pub(crate) scl: bool,
    pub(crate) sda: bool,
    pub(crate) phase: SlavePhase,
    /// Bits of the byte in progress, and those bits.
    pub(crate) count: u8,
    pub(crate) shift: u8,
    /// The transfer is a read: this block transmits.
    pub(crate) read: bool,
    /// Addressed by `IC_SAR`, as opposed to the general call.
    pub(crate) addressed: bool,
    /// The next received byte is the first after the address.
    pub(crate) first: bool,
    /// A ten-bit address: its first byte matched and the second is due; the
    /// whole of it matched, which a read's repeated START relies on.
    pub(crate) ten_second: bool,
    pub(crate) ten_matched: bool,
    /// The master acknowledged the byte just sent.
    pub(crate) acked: bool,
    /// What the slave means to pull low.
    pub(crate) sda_low: bool,
    pub(crate) scl_low: bool,
    /// What it pulls low on the pins now: each follows its wish at the
    /// tick in `sda_at`/`scl_at` ([`NEVER`] when it already has). SDA moves
    /// no sooner than `IC_SDA_TX_HOLD` after SCL fell, and a clock held for
    /// `RD_REQ` is let go `IC_SDA_SETUP - 1` cycles after the byte's first
    /// bit is on SDA.
    pub(crate) sda_pin: bool,
    pub(crate) scl_pin: bool,
    pub(crate) sda_at: u64,
    pub(crate) scl_at: u64,
    /// When SCL last fell on the pins, before the filter: what the hold
    /// time counts from.
    pub(crate) fell_at: u64,
    /// Why SCL is held, and the byte waiting for room in the RX FIFO.
    pub(crate) hold: u8,
    pub(crate) pending: u8,
    /// The byte being sent.
    pub(crate) tx: u8,
}

impl Slave {
    const IDLE: Slave = Slave {
        scl: true,
        sda: true,
        phase: SlavePhase::Idle,
        count: 0,
        shift: 0,
        read: false,
        addressed: false,
        first: false,
        ten_second: false,
        ten_matched: false,
        acked: false,
        sda_low: false,
        scl_low: false,
        sda_pin: false,
        scl_pin: false,
        sda_at: NEVER,
        scl_at: NEVER,
        fell_at: 0,
        hold: HOLD_NONE,
        pending: 0,
        tx: 0,
    };

    /// Whether the state machine is away from idle.
    pub(crate) fn active(&self) -> bool {
        !matches!(self.phase, SlavePhase::Idle | SlavePhase::Ignore)
    }

    /// Whether it is taking in an address, or the bytes of a write — what
    /// a disable turns into a NACK (`IC_ENABLE_STATUS.SLV_DISABLED_WHILE_BUSY`,
    /// cases (a) and (b)).
    pub(crate) fn receiving(&self) -> bool {
        match self.phase {
            SlavePhase::Addr | SlavePhase::AddrAck => true,
            SlavePhase::Rx | SlavePhase::RxAck => !self.read,
            _ => false,
        }
    }

    /// Let go of both lines and forget the transfer, keeping what the lines
    /// were last seen at and what is on the pins until the timing lets it
    /// go ([`State::slave_settle`]).
    pub(crate) fn release(&mut self, phase: SlavePhase) {
        *self = Slave {
            scl: self.scl,
            sda: self.sda,
            phase,
            sda_pin: self.sda_pin,
            scl_pin: self.scl_pin,
            sda_at: self.sda_at,
            scl_at: self.scl_at,
            fell_at: self.fell_at,
            ..Slave::IDLE
        };
    }

    /// The earliest tick a line of the slave's is due to move on.
    pub(crate) fn due(&self) -> u64 {
        self.sda_at.min(self.scl_at)
    }
}

/// One input line's spike filter (§12.2.11): what the pin shows, and since
/// when it has differed from the filtered level the slave and the bus
/// monitor go by ([`Slave::scl`], [`Slave::sda`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Filter {
    pub(crate) raw: bool,
    /// The tick the pin last moved away from the filtered level, or
    /// [`NEVER`] while the two agree.
    pub(crate) since: u64,
}

impl Filter {
    const IDLE: Filter = Filter {
        raw: true,
        since: NEVER,
    };
}

/// How to address the target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Target {
    Seven(u8),
    Ten(u16),
    GeneralCall,
}

/// What a popped command asks of the bus. Built under the state lock, run
/// without it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Plan {
    /// A STOP first: a repeated START with `IC_RESTART_EN` clear.
    pub(crate) stop_first: bool,
    /// A START and this address before the byte.
    pub(crate) address: Option<Target>,
    pub(crate) read: bool,
    /// The byte to send, for a write.
    pub(crate) data: u8,
    /// Whether a received byte is acknowledged.
    pub(crate) ack: bool,
    /// A STOP after the byte.
    pub(crate) stop: bool,
    /// Nothing but an abort: `IC_ENABLE.ABORT`, or a read under general call.
    pub(crate) abort: u32,
    /// Whether the transaction was open when the plan was made.
    pub(crate) was_open: bool,
    pub(crate) was_read: bool,
    /// A START byte before the address (`IC_TAR.SPECIAL` and
    /// `GC_OR_START`; §12.2.6.4).
    pub(crate) sbyte: bool,
    /// Nothing but a STOP: the TX FIFO ran dry on a configuration
    /// without `IC_EMPTYFIFO_HOLD_MASTER_EN`.
    pub(crate) stop_only: bool,
}

/// Everything the guest can see or change, plus the device's place in time.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct State {
    /// The configuration, which is not state.
    pub(crate) cfg: &'static Config,
    pub(crate) con: u32,
    pub(crate) tar: u32,
    pub(crate) sar: u32,
    pub(crate) ss_hcnt: u32,
    pub(crate) ss_lcnt: u32,
    pub(crate) fs_hcnt: u32,
    pub(crate) fs_lcnt: u32,
    pub(crate) intr_mask: u32,
    /// The latched bits of `IC_RAW_INTR_STAT`.
    pub(crate) raw: u32,
    pub(crate) rx_tl: u32,
    pub(crate) tx_tl: u32,
    /// `ENABLE` and `TX_CMD_BLOCK`; `ABORT` is `abort_req`.
    pub(crate) enable: u32,
    pub(crate) sda_hold: u32,
    pub(crate) abrt_source: u32,
    pub(crate) slv_data_nack: u32,
    pub(crate) dma_cr: u32,
    pub(crate) dma_tdlr: u32,
    pub(crate) dma_rdlr: u32,
    pub(crate) sda_setup: u32,
    pub(crate) ack_general_call: u32,
    pub(crate) fs_spklen: u32,
    /// Commands: `DAT`, `CMD`, `STOP`, `RESTART`.
    pub(crate) tx: VecDeque<u16>,
    /// Received bytes, with `FIRST_DATA_BYTE`.
    pub(crate) rx: VecDeque<u16>,
    pub(crate) flight: Option<Flight>,
    /// A START has happened and no STOP since.
    pub(crate) open: bool,
    /// The direction the open transaction runs in.
    pub(crate) open_read: bool,
    /// The next command is addressed whatever the bus state: the block was
    /// enabled since the last one.
    pub(crate) need_start: bool,
    /// The next received byte is the first after an address.
    pub(crate) first_rx: bool,
    /// `IC_ENABLE.ABORT` is set.
    pub(crate) abort_req: bool,
    /// Where the command that follows a completed one starts. Only ever set
    /// inside one catch-up, so it is not in a snapshot.
    pub(crate) chain_at: Option<u64>,
    /// What the master does to each line: `true` is released, `false`
    /// pulled low. Both released except while a command is on observed
    /// lines, or between two commands of a transfer that is.
    pub(crate) scl_out: bool,
    pub(crate) sda_out: bool,
    /// The tick the master last pulled SCL low on.
    pub(crate) scl_t0: u64,
    /// Somebody else's START has been seen on the lines and no STOP since.
    pub(crate) bus_busy: bool,
    /// The tick that START happened on: a master whose own START falls
    /// within the input path's delay of it (`IC_FS_SPKLEN + 2`, §12.2.14.1)
    /// cannot have seen it, and contends (§12.2.8).
    pub(crate) busy_at: u64,
    /// SCL's and SDA's spike filters, for the slave.
    pub(crate) filter: [Filter; 2],
    /// `IC_ENABLE_STATUS.SLV_DISABLED_WHILE_BUSY` and `SLV_RX_DATA_LOST`.
    pub(crate) enable_status: u32,
    pub(crate) slave: Slave,
    /// The tick this device has been advanced to.
    pub(crate) tick: u64,
}

impl State {
    pub(crate) fn power_on(cfg: &'static Config) -> State {
        State {
            cfg,
            con: cfg.con_reset,
            tar: 0x55,
            sar: 0x55,
            ss_hcnt: 0x28,
            ss_lcnt: 0x2f,
            fs_hcnt: 0x06,
            fs_lcnt: 0x0d,
            intr_mask: INTR_MASK_RESET,
            raw: 0,
            rx_tl: 0,
            tx_tl: 0,
            enable: 0,
            sda_hold: 1,
            abrt_source: 0,
            slv_data_nack: 0,
            dma_cr: 0,
            dma_tdlr: 0,
            dma_rdlr: 0,
            sda_setup: 0x64,
            ack_general_call: 1,
            fs_spklen: 7,
            tx: VecDeque::with_capacity(cfg.depth),
            rx: VecDeque::with_capacity(cfg.depth),
            flight: None,
            open: false,
            open_read: false,
            need_start: true,
            first_rx: false,
            abort_req: false,
            chain_at: None,
            scl_out: true,
            sda_out: true,
            scl_t0: 0,
            bus_busy: false,
            busy_at: 0,
            filter: [Filter::IDLE; 2],
            enable_status: 0,
            slave: Slave::IDLE,
            tick: 0,
        }
    }

    pub(crate) fn enabled(&self) -> bool {
        self.enable & ENABLE_ENABLE != 0
    }

    /// The `HCNT`/`LCNT` pair `IC_CON.SPEED` selects.
    pub(crate) fn counts(&self) -> (u64, u64) {
        let (h, l) = if (self.con >> CON_SPEED_SHIFT) & 3 == 1 {
            (self.ss_hcnt, self.ss_lcnt)
        } else {
            (self.fs_hcnt, self.fs_lcnt)
        };
        (u64::from(h), u64::from(l))
    }

    /// How long the master holds SCL high, in ticks of clk_sys: datasheet
    /// §12.2.14.1, "the DW_apb_i2c adds `IC_*_SPKLEN + 7` cycles to the
    /// programmed `*_HCNT` value".
    pub(crate) fn high_ticks(&self) -> u64 {
        self.counts().0 + u64::from(self.fs_spklen) + 7
    }

    /// How long it holds SCL low: "the counting logic for SCL low counts to
    /// `*_LCNT + 1`".
    pub(crate) fn low_ticks(&self) -> u64 {
        self.counts().1 + 1
    }

    /// How long after SCL falls the master moves SDA: `IC_SDA_TX_HOLD`,
    /// inside the low time.
    pub(crate) fn hold_ticks(&self) -> u64 {
        u64::from(self.sda_hold & 0xffff).clamp(1, self.low_ticks().saturating_sub(1).max(1))
    }

    /// One SCL period in ticks of clk_sys.
    pub(crate) fn scl_ticks(&self) -> u64 {
        self.high_ticks() + self.low_ticks()
    }

    /// The longest pulse the spike filters suppress (§12.2.11):
    /// `IC_FS_SPKLEN`, which is never below one.
    pub(crate) fn spike_ticks(&self) -> u64 {
        u64::from(self.fs_spklen.max(1))
    }

    /// How long an input takes from the pin to the logic behind the
    /// filter: "the digital filtering applied to the SCL line incurs a
    /// delay of `SPKLEN + 2` ic_clk cycles" (§12.2.14.1) — the two-stage
    /// synchroniser and the filter's count (§12.2.11).
    pub(crate) fn input_ticks(&self) -> u64 {
        self.spike_ticks() + 2
    }

    /// How long after SCL falls the slave moves SDA: `IC_SDA_TX_HOLD`, of
    /// which "seven cycles in slave mode" is the least that is implemented
    /// (`IC_SDA_HOLD`, Table 1137's description).
    pub(crate) fn slave_hold_ticks(&self) -> u64 {
        u64::from(self.sda_hold & 0xffff).max(7)
    }

    /// How long a slave transmitter that held SCL for `RD_REQ` keeps it
    /// low after putting the first bit on SDA: `(IC_SDA_SETUP - 1)` cycles,
    /// as the register's note computes the setup time.
    pub(crate) fn setup_ticks(&self) -> u64 {
        u64::from(self.sda_setup).saturating_sub(1)
    }

    /// Whether `IC_TAR` asks for a START byte before each address
    /// (`SPECIAL` and `GC_OR_START`).
    pub(crate) fn start_byte(&self) -> bool {
        self.tar & (TAR_SPECIAL | TAR_GC_OR_START) == TAR_SPECIAL | TAR_GC_OR_START
    }

    /// The slave half not disabled, and the block enabled — or disabled
    /// in the middle of a transfer it is still seeing out.
    pub(crate) fn slave_on(&self) -> bool {
        self.con & CON_SLAVE_DISABLE == 0 && (self.enabled() || self.slave.active())
    }

    /// Whether the master state machine is away from idle: a command on
    /// the bus, or a transfer left open — the master holding the clock low
    /// until the next command (§12.2.7.1).
    pub(crate) fn master_active(&self) -> bool {
        self.flight.is_some() || self.open
    }

    /// The core's `ic_en`, which `IC_ENABLE_STATUS.IC_EN` reads: set with
    /// `IC_ENABLE.ENABLE`, and falling only once both state machines are
    /// idle. A master disabled mid-command finishes the command before
    /// `ic_en` falls (DW_apb_i2c databook, signal `ic_en`), and one disabled
    /// while it holds the bus
    /// for a command without STOP "continues to remain active, holding the
    /// SCL line low" (§12.2.10.3), until it is enabled again or reset.
    pub(crate) fn ic_en(&self) -> bool {
        self.enabled() || self.master_active() || self.slave.active()
    }

    /// Clear what `ic_en` falling clears, once it has. Idempotent: a
    /// disabled, idle block sets none of those bits.
    pub(crate) fn settle_en(&mut self) {
        if !self.ic_en() {
            self.raw &= !INT_CLEARED_BY_DISABLE;
            self.bus_busy = false;
        }
    }

    pub(crate) fn raw_intr(&self) -> u32 {
        let mut raw = self.raw;
        if self.enabled() {
            if self.rx.len() > self.rx_tl as usize {
                raw |= INT_RX_FULL;
            }
            let shifted = self.con & CON_TX_EMPTY_CTRL == 0
                || self
                    .flight
                    .is_none_or(|f| f.wire.is_some_and(|w| w.phase == PH_HOLD));
            if self.tx.len() <= self.tx_tl as usize && shifted {
                raw |= INT_TX_EMPTY;
            }
        } else if self.ic_en() {
            // "The TX FIFO looks like it has no data within it, so this bit
            // is set to 1, provided there is activity in the master or slave
            // state machines" (IC_RAW_INTR_STAT.TX_EMPTY).
            raw |= INT_TX_EMPTY;
        }
        raw
    }

    pub(crate) fn status(&self) -> u32 {
        let mut status = 0;
        if self.master_active() {
            status |= STATUS_ACTIVITY | STATUS_MST_ACTIVITY;
        }
        if self.slave.active() {
            status |= STATUS_ACTIVITY | STATUS_SLV_ACTIVITY;
        }
        if self.tx.len() < self.cfg.depth {
            status |= STATUS_TFNF;
        }
        if self.tx.is_empty() {
            status |= STATUS_TFE;
        }
        if !self.rx.is_empty() {
            status |= STATUS_RFNE;
        }
        if self.rx.len() == self.cfg.depth {
            status |= STATUS_RFF;
        }
        status
    }

    /// Whether the master addresses in ten bits: `IC_CON` bit 4, or
    /// `IC_TAR` bit 12 where the configuration put it there.
    pub(crate) fn ten_bit_master(&self) -> bool {
        if self.cfg.tar_10bit {
            self.tar & TAR_10BITADDR_MASTER != 0
        } else {
            self.con & CON_10BITADDR_MASTER != 0
        }
    }

    pub(crate) fn target(&self) -> Target {
        if self.tar & TAR_SPECIAL != 0 && self.tar & TAR_GC_OR_START == 0 {
            Target::GeneralCall
        } else if self.ten_bit_master() {
            Target::Ten((self.tar & 0x3ff) as u16)
        } else {
            Target::Seven((self.tar & 0x7f) as u8)
        }
    }

    /// Show what a finished command did.
    pub(crate) fn complete(&mut self, flight: Flight, outcome: Outcome) {
        self.flight = None;
        self.chain_at = Some(flight.done_at);
        if let Some(byte) = outcome.rx {
            self.receive(byte);
        }
        if outcome.stop_det {
            self.raw |= INT_STOP_DET;
        }
        self.open = outcome.open;
        self.open_read = outcome.read;
        if outcome.abort != 0 {
            let flushed = (self.tx.len() as u32) << ABRT_FLUSH_CNT_SHIFT;
            self.abrt_source = (self.abrt_source & ABRT_SOURCES) | outcome.abort | flushed;
            self.raw |= INT_TX_ABRT;
            self.tx.clear();
            self.rx.clear();
            self.abort_req = false;
        }
    }

    /// A byte a read command received, into the RX FIFO — which, the block
    /// disabled, is held in reset and takes nothing.
    pub(crate) fn receive(&mut self, byte: u8) {
        if !self.enabled() {
            return;
        }
        if self.rx.len() < self.cfg.depth {
            let first = if core::mem::take(&mut self.first_rx) {
                DATA_FIRST
            } else {
                0
            };
            self.rx.push_back(u16::from(byte) | first);
        } else {
            self.raw |= INT_RX_OVER;
        }
    }

    /// Run the engine as far as it goes at `self.tick` without an outward
    /// call: `Some` is a command to put on the bus. `scl` and `sda` are
    /// whether each line is there and idle high.
    pub(crate) fn step(&mut self, scl: bool, sda: bool) -> Option<Plan> {
        if let Some(flight) = self.flight {
            let outcome = flight.outcome?;
            if flight.done_at > self.tick {
                return None;
            }
            self.complete(flight, outcome);
        }
        let ready = self.enabled() && self.con & CON_MASTER_MODE != 0;
        let base = Plan {
            stop_first: false,
            address: None,
            read: false,
            data: 0,
            ack: false,
            stop: false,
            abort: 0,
            was_open: self.open,
            was_read: self.open_read,
            sbyte: false,
            stop_only: false,
        };
        let plan = if ready && self.abort_req {
            Plan {
                stop: self.open,
                abort: ABRT_USER_ABRT,
                ..base
            }
        } else if ready
            && self.raw & INT_TX_ABRT == 0
            && self.enable & ENABLE_TX_CMD_BLOCK == 0
            // A clock line that is not high is a clock being stretched: the
            // command waits in the FIFO for it.
            && scl
            && let Some(cmd) = self.tx.pop_front()
        {
            let read = cmd & CMD_READ != 0;
            let stop = cmd & CMD_STOP != 0;
            let target = self.target();
            let addressed =
                !self.open || self.need_start || cmd & CMD_RESTART != 0 || self.open_read != read;
            if !sda {
                // A one sent and a zero read back.
                Plan {
                    stop: self.open,
                    abort: ABRT_ARB_LOST,
                    ..base
                }
            } else if read && target == Target::GeneralCall {
                Plan {
                    stop: self.open,
                    abort: ABRT_GCALL_READ,
                    ..base
                }
            } else if addressed && self.con & CON_RESTART_EN == 0 && self.start_byte() {
                // A START byte is followed by a repeated START, which the
                // master may not send (IC_CON.IC_RESTART_EN's description).
                Plan {
                    stop: self.open,
                    abort: ABRT_SBYTE_NORSTRT,
                    ..base
                }
            } else if addressed
                && read
                && self.con & CON_RESTART_EN == 0
                && matches!(target, Target::Ten(_))
            {
                // A ten-bit read turns the bus round with a repeated START.
                Plan {
                    stop: self.open,
                    abort: ABRT_10B_RD_NORSTRT,
                    ..base
                }
            } else {
                // The last byte of a read is the one the master does not
                // acknowledge.
                let turns = self
                    .tx
                    .front()
                    .is_some_and(|next| next & CMD_RESTART != 0 || next & CMD_READ == 0);
                // Without IC_EMPTYFIFO_HOLD_MASTER_EN an empty FIFO is the
                // end of the transfer, so the read it leaves last is NACKed.
                // The part decides at the end of the byte, and a command
                // written while it is on the bus would still be in time;
                // here it is decided as the byte starts.
                let last = !self.cfg.hold_on_empty && self.tx.is_empty();
                if addressed {
                    self.need_start = false;
                    self.first_rx = read;
                }
                Plan {
                    stop_first: addressed && self.open && self.con & CON_RESTART_EN == 0,
                    sbyte: addressed && self.start_byte(),
                    address: addressed.then_some(target),
                    read,
                    data: cmd as u8,
                    ack: !(stop || turns || last),
                    stop,
                    ..base
                }
            }
        } else if !self.cfg.hold_on_empty && self.open && self.tx.is_empty() {
            // Without IC_EMPTYFIFO_HOLD_MASTER_EN the master does not hold
            // the bus for a command that has not come: the transfer ends
            // with a STOP once the last one has finished (DW_apb_i2c
            // databook, "Master Transmit and Master Receive").
            Plan {
                stop: true,
                stop_only: true,
                ..base
            }
        } else {
            self.chain_at = None;
            // A disabled master that has just finished its command is idle.
            self.settle_en();
            return None;
        };
        self.flight = Some(Flight {
            start: self.chain_at.take().unwrap_or(self.tick),
            done_at: NEVER,
            outcome: None,
            wire: None,
        });
        if plan.abort == 0 {
            self.raw |= INT_ACTIVITY;
            if plan.address.is_some() {
                self.raw |= INT_START_DET;
            }
        }
        Some(plan)
    }

    /// `IC_ENABLE.ENABLE` fell (§12.2.10.3; the `IC_ENABLE.ENABLE` field;
    /// DW_apb_i2c databook, "Registers and Field Descriptions" and signal
    /// `ic_en`). Both FIFOs are flushed and held in reset, `RX_FULL` drops
    /// with them, and `TX_FLUSH_CNT` clears — at once. Nothing else stops
    /// here: a master finishes the command it is on (a read's byte is
    /// NACKed, a STOP goes out only if the command asked for one), and a
    /// slave sees its transfer through to the next acknowledge, which it
    /// refuses. The interrupts that wait for idle clear when `ic_en` falls
    /// ([`State::settle_en`]).
    pub(crate) fn disable(&mut self) {
        self.tx.clear();
        self.rx.clear();
        self.abrt_source &= ABRT_SOURCES;
        self.abort_req = false;
        self.first_rx = false;
        // IC_ENABLE_STATUS, cases (a) and (b): an address or a write's data
        // coming in will be NACKed; "the data phase of the I2C transfer has
        // been entered" is a received byte lost.
        if self.slave_on() && self.slave.receiving() {
            self.enable_status |= ENSTAT_SLV_DISABLED_WHILE_BUSY;
            if matches!(self.slave.phase, SlavePhase::Rx | SlavePhase::RxAck) {
                self.enable_status |= ENSTAT_SLV_RX_DATA_LOST;
            }
        }
        match self.slave.hold {
            // A byte waiting for room in a FIFO now held in reset is the one
            // refused; a read request waiting for a byte nobody can now
            // write is given none. Either way the clock goes.
            HOLD_RX | HOLD_TX => self.slave.release(SlavePhase::Ignore),
            _ => {}
        }
        self.settle_en();
    }

    /// Play the command in flight on the lines as far as it goes at `now`,
    /// `scl` and `sda` being what the pins show. Returns [`WIRE_DROVE`] if
    /// it changed what the master drives — the caller puts that on the
    /// pins and calls again with what they then show — and
    /// [`WIRE_ABORTED`] if the command ended in an abort.
    pub(crate) fn wire_step(&mut self, now: u64, scl: bool, sda: bool) -> u8 {
        let (low, high, hold) = (self.low_ticks(), self.high_ticks(), self.hold_ticks());
        let Some(mut flight) = self.flight else {
            return 0;
        };
        let Some(mut w) = flight.wire else {
            return 0;
        };
        // Disabled, there is no next command to wait for: the byte in hand
        // is the last, and "does not acknowledge the transfer" (the
        // `IC_ENABLE.ENABLE` field).
        let next_due = self.enabled() && !self.abort_req;
        let mut result = 0;
        loop {
            if w.idx >= w.len {
                flight.outcome = Some(w.out);
                flight.done_at = self.tick;
                flight.wire = None;
                self.flight = Some(flight);
                if w.out.abort != 0 {
                    result |= WIRE_ABORTED;
                }
                return result;
            }
            let item = w.items[usize::from(w.idx)];
            if w.phase == PH_SDA && w.bit == 0 && self.scl_out {
                // The master is not holding the clock.
                match item {
                    // A START on a free bus is SDA falling, at once.
                    Item::Start => w.phase = PH_ACT,
                    // Nothing of ours is open on the lines.
                    Item::Stop => {
                        w.out.stop_det = true;
                        w.out.open = false;
                        w.next(now);
                        continue;
                    }
                    // A transfer begun while nobody watched: take the clock.
                    Item::Tx { .. } | Item::Rx { .. } => {
                        self.scl_out = false;
                        self.scl_t0 = now;
                        w.at = now.saturating_add(hold);
                        result |= WIRE_DROVE;
                        break;
                    }
                }
            }
            if let Item::Rx { wait: true, .. } = item
                && w.bit == 8
                && w.phase == PH_SDA
                && w.at <= now
                && self.tx.is_empty()
                && next_due
            {
                // The byte is in; the acknowledge waits for the next
                // command, and so does the clock.
                if let Some(byte) = w.out.rx.take() {
                    self.receive(byte);
                }
                w.phase = PH_HOLD;
                w.at = NEVER;
            }
            if w.phase == PH_HOLD {
                if self.tx.is_empty() && next_due {
                    break;
                }
                w.phase = PH_SDA;
                w.at = now;
            }
            if let Item::Rx {
                byte, wait: true, ..
            } = item
                && w.bit == 8
                && w.phase == PH_SDA
                && w.at <= now
            {
                // Another read without RESTART goes on with this target;
                // anything else ends the read with a NACK.
                let ack = next_due
                    && self
                        .tx
                        .front()
                        .is_some_and(|next| next & CMD_READ != 0 && next & CMD_RESTART == 0);
                w.items[usize::from(w.idx)] = Item::Rx {
                    byte,
                    ack,
                    wait: false,
                };
                continue;
            }
            if w.phase == PH_HIGH {
                if !scl {
                    // Another master's low time, or a slave stretching.
                    w.at = NEVER;
                    break;
                }
                w.phase = PH_ACT;
                w.at = now.saturating_add(high);
            }
            if w.at > now {
                break;
            }
            match w.phase {
                PH_SDA => {
                    let level = match item {
                        Item::Start => true,
                        Item::Stop => false,
                        Item::Tx { byte, ack, .. } | Item::Rx { byte, ack, .. } => {
                            if w.bit < 8 {
                                (byte >> (7 - w.bit)) & 1 != 0
                            } else {
                                !ack
                            }
                        }
                    };
                    w.phase = PH_RELEASE;
                    w.at = self
                        .scl_t0
                        .saturating_add(low)
                        .max(now.saturating_add(low - hold.min(low)));
                    if self.sda_out != level {
                        self.sda_out = level;
                        result |= WIRE_DROVE;
                        break;
                    }
                }
                PH_RELEASE => {
                    self.scl_out = true;
                    w.phase = PH_HIGH;
                    w.at = now;
                    result |= WIRE_DROVE;
                    break;
                }
                PH_ACT => {
                    match item {
                        Item::Start => {
                            self.sda_out = false;
                            // Ours now, whoever else started with us.
                            self.bus_busy = false;
                            w.phase = PH_END;
                            w.at = now.saturating_add(high);
                        }
                        Item::Stop => {
                            self.sda_out = true;
                            w.out.stop_det = true;
                            w.out.open = false;
                            w.phase = PH_END;
                            w.at = now.saturating_add(low);
                        }
                        Item::Tx { byte, nack, .. } => {
                            if w.bit < 8 {
                                if (byte >> (7 - w.bit)) & 1 != 0 && !sda {
                                    // A one sent and a zero read back:
                                    // another master has the bus (§12.2.8),
                                    // and the output stages go off.
                                    self.scl_out = true;
                                    self.sda_out = true;
                                    // The bus is the winner's until its STOP.
                                    self.bus_busy = true;
                                    self.busy_at = 0;
                                    w.out.abort = ABRT_ARB_LOST;
                                    w.out.open = false;
                                    w.idx = w.len;
                                    result |= WIRE_DROVE;
                                    break;
                                }
                            } else {
                                w.acked = !sda;
                            }
                            self.scl_out = false;
                            self.scl_t0 = now;
                            w.bit += 1;
                            // The START byte's acknowledge is a dummy that
                            // nobody may give (§12.2.6.4): one given is the
                            // abort.
                            let refused = if nack == ABRT_SBYTE_ACKDET {
                                w.acked
                            } else {
                                !w.acked
                            };
                            if w.bit == 9 {
                                if refused {
                                    // Nobody answered: a STOP, and nothing
                                    // else of the command.
                                    w.out.abort = nack;
                                    w.items[usize::from(w.idx) + 1] = Item::Stop;
                                    w.len = w.idx + 2;
                                }
                                w.next(now.saturating_add(hold));
                            } else {
                                w.phase = PH_SDA;
                                w.at = now.saturating_add(hold);
                            }
                        }
                        Item::Rx { .. } => {
                            if w.bit < 8 {
                                w.shift = (w.shift << 1) | u8::from(sda);
                                if w.bit == 7 {
                                    w.out.rx = Some(w.shift);
                                }
                            }
                            self.scl_out = false;
                            self.scl_t0 = now;
                            w.bit += 1;
                            if w.bit == 9 {
                                w.next(now.saturating_add(hold));
                            } else {
                                w.phase = PH_SDA;
                                w.at = now.saturating_add(hold);
                            }
                        }
                    }
                    result |= WIRE_DROVE;
                    break;
                }
                _ => match item {
                    Item::Start => {
                        self.scl_out = false;
                        self.scl_t0 = now;
                        w.out.open = true;
                        w.next(now.saturating_add(hold));
                        result |= WIRE_DROVE;
                        break;
                    }
                    // After a STOP the bus has been free for a low time.
                    _ => w.next(now),
                },
            }
        }
        flight.wire = Some(w);
        self.flight = Some(flight);
        result
    }

    /// The lines as the logic behind the input filters now has them, the
    /// pins having moved at tick `at`: an edge for the slave, and for a
    /// master keeping track of whose bus it is. Returns whether anything
    /// software can see moved.
    pub(crate) fn edge(&mut self, at: u64, now: u64, scl: bool, sda: bool) -> bool {
        let (scl_was, sda_was) = (self.slave.scl, self.slave.sda);
        self.slave.scl = scl;
        self.slave.sda = sda;
        if !self.ic_en() {
            return false;
        }
        let before = (self.raw, self.rx.len(), self.tx.len());
        if scl != scl_was {
            // With both lines moving at once the clock is taken first, and
            // SDA is then not moving under a high clock.
            if self.slave_on() {
                if scl {
                    self.slave_rise(sda);
                } else {
                    self.slave_fall(now);
                }
            }
        } else if sda != sda_was && scl {
            // SDA moving under a high clock: a START or a STOP.
            if !self.flight.is_some_and(|f| f.wire.is_some()) {
                self.bus_busy = !sda;
                if !sda {
                    self.busy_at = at;
                }
                // Somebody else's: START_DET is "regardless of whether
                // DW_apb_i2c is operating in slave or master mode", and a
                // master "issues the STOP_DET interrupt irrespective of
                // whether master is active or not" (IC_CON bit 10, read-only
                // zero; IC_RAW_INTR_STAT).
                if self.con & CON_MASTER_MODE != 0 {
                    self.raw |= if sda { INT_STOP_DET } else { INT_START_DET };
                }
            }
            if self.slave_on() {
                if sda {
                    self.slave_stop();
                } else {
                    self.slave_start();
                }
            }
        }
        self.settle_en();
        before != (self.raw, self.rx.len(), self.tx.len())
    }

    pub(crate) fn slave_start(&mut self) {
        self.raw |= INT_START_DET | INT_ACTIVITY;
        if self.slave.addressed {
            self.raw |= INT_RESTART_DET;
        }
        let ten = self.slave.ten_matched;
        self.slave.release(SlavePhase::Addr);
        self.slave.ten_matched = ten;
    }

    pub(crate) fn slave_stop(&mut self) {
        if self.slave.addressed || self.con & CON_STOP_DET_IFADDRESSED == 0 {
            self.raw |= INT_STOP_DET;
        }
        self.slave.release(SlavePhase::Idle);
    }

    /// SCL rose: the receiver's sampling edge.
    pub(crate) fn slave_rise(&mut self, sda: bool) {
        match self.slave.phase {
            SlavePhase::Addr | SlavePhase::Rx if self.slave.count < 8 => {
                self.slave.shift = (self.slave.shift << 1) | u8::from(sda);
                self.slave.count += 1;
            }
            SlavePhase::TxAck => self.slave.acked = !sda,
            // A one sent and a zero on the line as the clock rises: "the
            // slave transmitter has lost arbitration" (IC_TX_ABRT_SOURCE
            // bits 14 and 12) — another transmitter is answering too.
            // (Only with a byte loaded: a slave still waiting for `RD_REQ`'s
            // byte sends nothing to lose.)
            SlavePhase::Tx
                if self.slave.hold == HOLD_NONE
                    && self.slave.count < 8
                    && !self.slave.sda_low
                    && !self.slave.sda_pin
                    && !sda =>
            {
                self.slave_abort(ABRT_SLV_ARBLOST | ABRT_ARB_LOST);
                self.slave.release(SlavePhase::Ignore);
            }
            _ => {}
        }
    }

    /// SCL fell: the transmitter's edge, and where a whole byte is acted on.
    pub(crate) fn slave_fall(&mut self, now: u64) {
        let quitting = !self.enabled()
            && match self.slave.phase {
                SlavePhase::AddrAck | SlavePhase::RxAck | SlavePhase::TxAck => true,
                SlavePhase::Rx => self.slave.count == 8,
                _ => false,
            };
        if quitting {
            // Disabled: an acknowledge given before is finished, and the
            // transfer goes no further — the next byte in is refused, no
            // byte more goes out, and what the remote master does next is
            // its own business (DW_apb_i2c databook, IC_ENABLE_STATUS).
            if self.slave.phase == SlavePhase::TxAck && !self.slave.acked {
                self.raw |= INT_RX_DONE;
            }
            self.slave.release(SlavePhase::Ignore);
            return;
        }
        match self.slave.phase {
            SlavePhase::Addr if self.slave.count == 8 => self.slave_address(),
            SlavePhase::AddrAck => {
                self.slave.sda_low = false;
                self.slave.count = 0;
                self.slave.shift = 0;
                if self.slave.ten_second {
                    self.slave.phase = SlavePhase::Addr;
                } else if self.slave.read {
                    self.slave_request(true, now);
                } else {
                    self.slave.phase = SlavePhase::Rx;
                    self.slave.first = true;
                }
            }
            SlavePhase::Rx if self.slave.count == 8 => {
                let byte = self.slave.shift;
                self.slave.count = 0;
                self.slave.shift = 0;
                if self.rx.len() >= self.cfg.depth && self.con & CON_RX_FIFO_FULL_HLD != 0 {
                    // §12.2.10.1.3: "holds the I2C SCL line low until the
                    // Rx FIFO has some space".
                    self.slave.hold = HOLD_RX;
                    self.slave.pending = byte;
                    self.slave.scl_low = true;
                } else {
                    self.slave_take(byte);
                }
            }
            SlavePhase::RxAck => {
                self.slave.sda_low = false;
                self.slave.phase = SlavePhase::Rx;
            }
            SlavePhase::Tx => {
                self.slave.count += 1;
                if self.slave.count < 8 {
                    self.slave.sda_low = (self.slave.tx >> (7 - self.slave.count)) & 1 == 0;
                } else {
                    self.slave.sda_low = false;
                    self.slave.acked = false;
                    self.slave.phase = SlavePhase::TxAck;
                }
            }
            SlavePhase::TxAck => {
                if self.slave.acked {
                    self.slave_request(false, now);
                } else {
                    // The master has all it wants (§12.2.10.1.4).
                    self.raw |= INT_RX_DONE;
                    if !self.tx.is_empty() {
                        self.slave_flush();
                    }
                    self.slave.phase = SlavePhase::Ignore;
                }
            }
            _ => {}
        }
    }

    /// A whole address byte is in: is it ours?
    pub(crate) fn slave_address(&mut self) {
        let byte = self.slave.shift;
        self.slave.count = 0;
        self.slave.shift = 0;
        // UM10204 §3.1.11: `11110xx0`, then the low eight bits; a read
        // repeats the START and sends `11110xx1` alone.
        let header = 0xf0 | ((self.sar >> 7) as u8 & 0x06);
        let mut matched = false;
        let mut second = false;
        if !self.enabled() {
            // Disabled while the address came in: NACKed, whoever it is for
            // (IC_ENABLE_STATUS.SLV_DISABLED_WHILE_BUSY, case (a)/(b)).
            self.slave.release(SlavePhase::Ignore);
            return;
        }
        if core::mem::take(&mut self.slave.ten_second) {
            if byte == self.sar as u8 {
                matched = true;
                self.slave.ten_matched = true;
                self.slave.addressed = true;
                self.slave.read = false;
            }
        } else if self.con & CON_10BITADDR_SLAVE != 0 {
            if byte == header {
                second = true;
                self.slave.ten_matched = false;
            } else if byte == header | 1 && self.slave.ten_matched {
                matched = true;
                self.slave.addressed = true;
                self.slave.read = true;
            }
        } else if byte >> 1 == (self.sar & 0x7f) as u8 {
            matched = true;
            self.slave.addressed = true;
            self.slave.read = byte & 1 != 0;
        }
        if !matched && !second && byte == 0 && self.ack_general_call & 1 != 0 {
            matched = true;
            self.slave.addressed = false;
            self.slave.read = false;
            self.raw |= INT_GEN_CALL;
        }
        if matched || second {
            self.slave.ten_second = second;
            self.slave.sda_low = true;
            self.slave.phase = SlavePhase::AddrAck;
            self.raw |= INT_ACTIVITY;
        } else {
            self.slave.ten_matched = false;
            self.slave.phase = SlavePhase::Ignore;
        }
    }

    /// A received data byte: into the RX FIFO, and acknowledged.
    pub(crate) fn slave_take(&mut self, byte: u8) {
        if self.slv_data_nack & 1 != 0 {
            // "The data transfer is aborted and the data received is not
            // pushed to the receive buffer."
            self.slave.phase = SlavePhase::Ignore;
            return;
        }
        let first = if core::mem::take(&mut self.slave.first) {
            DATA_FIRST
        } else {
            0
        };
        if self.rx.len() < self.cfg.depth {
            self.rx.push_back(u16::from(byte) | first);
        } else {
            self.raw |= INT_RX_OVER;
        }
        self.slave.sda_low = true;
        self.slave.phase = SlavePhase::RxAck;
    }

    /// A transmit abort for `source`: `TX_ABRT`, and both FIFOs flushed —
    /// "whenever there is a transmit abort caused by any of the events
    /// tracked by the IC_TX_ABRT_SOURCE register" (IC_RAW_INTR_STAT.TX_ABRT;
    /// IC_RXFLR) — with the commands thrown away in `TX_FLUSH_CNT`.
    pub(crate) fn slave_abort(&mut self, source: u32) {
        let flushed = (self.tx.len() as u32) << ABRT_FLUSH_CNT_SHIFT;
        self.abrt_source = (self.abrt_source & ABRT_SOURCES) | source | flushed;
        self.raw |= INT_TX_ABRT;
        self.tx.clear();
        self.rx.clear();
    }

    /// Throw away what the TX FIFO holds, as a transmit abort.
    pub(crate) fn slave_flush(&mut self) {
        self.slave_abort(ABRT_SLVFLUSH_TXFIFO);
    }

    /// The master wants a byte: the first of a read (`first`), or another
    /// after acknowledging the last.
    pub(crate) fn slave_request(&mut self, first: bool, now: u64) {
        if first && !self.tx.is_empty() {
            // §12.2.10.1.2 step 4: old data is flushed with a TX_ABRT.
            self.slave_flush();
        }
        self.slave.phase = SlavePhase::Tx;
        self.slave.count = 0;
        self.slave.sda_low = false;
        if self.tx.is_empty() || self.raw & INT_TX_ABRT != 0 {
            // "Asserts the RD_REQ interrupt and holds the SCL line low. It
            // remains in a wait state until software responds."
            self.raw |= INT_RD_REQ;
            self.slave.hold = HOLD_TX;
            self.slave.scl_low = true;
        } else {
            self.slave_load(now);
        }
    }

    /// Take the next byte to send from the TX FIFO and put its first bit on
    /// SDA at `now`, letting go of the clock — `IC_SDA_SETUP - 1` cycles
    /// later if it was held for the byte (`IC_SDA_SETUP`: "the amount of
    /// time delay introduced in the rising edge of SCL - relative to SDA
    /// changing - when DW_apb_i2c services a read request in
    /// slave-transmitter operation").
    pub(crate) fn slave_load(&mut self, now: u64) {
        let Some(word) = self.tx.pop_front() else {
            return;
        };
        self.slave.tx = word as u8;
        self.slave.count = 0;
        self.slave.sda_low = self.slave.tx & 0x80 == 0;
        self.slave.hold = HOLD_NONE;
        self.slave.scl_low = false;
        if self.slave.scl_pin {
            self.slave.scl_at = now.saturating_add(self.setup_ticks());
        }
    }

    /// After a register access at `now`: let go of a clock held for
    /// something software has now done.
    pub(crate) fn slave_service(&mut self, now: u64) {
        match self.slave.hold {
            HOLD_TX if !self.tx.is_empty() && self.raw & INT_TX_ABRT == 0 => self.slave_load(now),
            HOLD_RX if self.rx.len() < self.cfg.depth => {
                self.slave.hold = HOLD_NONE;
                self.slave.scl_low = false;
                self.slave_take(self.slave.pending);
            }
            _ => {}
        }
    }

    /// Put what the slave means to pull low on the pins, as far as the
    /// timing allows at `now`, and say when the rest is due.
    pub(crate) fn slave_settle(&mut self, now: u64) {
        let hold = self.slave_hold_ticks();
        let slave = &mut self.slave;
        if slave.sda_low == slave.sda_pin {
            slave.sda_at = NEVER;
        } else {
            // "The hold time of SDA during transmit ... after SCL goes from
            // HIGH to LOW" (IC_SDA_HOLD).
            let due = now.max(slave.fell_at.saturating_add(hold));
            if due <= now {
                slave.sda_pin = slave.sda_low;
                slave.sda_at = NEVER;
            } else {
                slave.sda_at = due;
            }
        }
        if slave.scl_low == slave.scl_pin {
            slave.scl_at = NEVER;
        } else if slave.scl_low || slave.scl_at == NEVER || slave.scl_at <= now {
            // Holding the clock is at once; letting it go waits out the
            // data setup time, if a byte was just put on SDA.
            slave.scl_pin = slave.scl_low;
            slave.scl_at = NEVER;
        }
    }

    /// The earliest tick a filtered edge or a line of the slave's is due
    /// on, or [`NEVER`].
    pub(crate) fn timer_due(&self) -> u64 {
        let delay = self.input_ticks();
        let mut due = self.slave.due();
        for filter in &self.filter {
            if filter.since != NEVER {
                due = due.min(filter.since.saturating_add(delay));
            }
        }
        due
    }

    /// The filter's level of line 0 (SCL) or 1 (SDA) becomes `level`, the
    /// pin having moved at `at`; taken at `now`.
    pub(crate) fn apply(&mut self, line: usize, level: bool, at: u64, now: u64) -> bool {
        let (scl, sda) = if line == 0 {
            (level, self.slave.sda)
        } else {
            (self.slave.scl, level)
        };
        let moved = self.edge(at, now, scl, sda);
        self.slave_settle(now);
        moved
    }

    /// Everything the filters and the slave's lines owe up to `now`, in
    /// the order it falls due. Returns whether anything was due — the
    /// caller then puts the slave's lines on the pins and drives the
    /// outputs.
    pub(crate) fn timers(&mut self, now: u64) -> bool {
        let mut moved = false;
        loop {
            let delay = self.input_ticks();
            let due = |f: &Filter| {
                if f.since == NEVER {
                    NEVER
                } else {
                    f.since.saturating_add(delay)
                }
            };
            let (scl_due, sda_due) = (due(&self.filter[0]), due(&self.filter[1]));
            // Two lines due together are taken in the order that makes no
            // START or STOP of them, as the master drives them: the clock
            // first when it is falling, SDA first otherwise.
            let line = if scl_due < sda_due || (scl_due == sda_due && !self.filter[0].raw) {
                0
            } else {
                1
            };
            let filter_due = scl_due.min(sda_due);
            let slave_due = self.slave.due();
            if filter_due <= now && filter_due <= slave_due {
                let filter = &mut self.filter[line];
                let (level, at) = (filter.raw, filter.since);
                filter.since = NEVER;
                self.apply(line, level, at, filter_due);
                // Whatever it did, the slave's lines may have moved.
                moved = true;
            } else if slave_due <= now {
                self.slave_settle(slave_due);
                moved = true;
            } else {
                return moved;
            }
        }
    }

    /// SCL and SDA are now `scl` and `sda` on the pins, having moved at
    /// `now`: through the spike filters (§12.2.11) to the slave and the bus
    /// monitor — straight through only while the block is off, or is a
    /// master alone playing its own command, which needs no monitor to tell
    /// it what it drives. Returns whether anything moved.
    pub(crate) fn raw_edge(&mut self, now: u64, scl: bool, sda: bool) -> bool {
        let mut moved = self.timers(now);
        if !scl && self.filter[0].raw {
            self.slave.fell_at = now;
        }
        let own = self.flight.is_some_and(|f| f.wire.is_some());
        if !self.slave_on() && (own || !self.ic_en()) {
            self.filter = [
                Filter {
                    raw: scl,
                    since: NEVER,
                },
                Filter {
                    raw: sda,
                    since: NEVER,
                },
            ];
            return moved | self.edge(now, now, scl, sda);
        }
        let spike = self.spike_ticks();
        for (line, level) in [(0, scl), (1, sda)] {
            let filter = self.filter[line];
            if filter.raw == level {
                continue;
            }
            self.filter[line].raw = level;
            if filter.since == NEVER {
                // Away from the filtered level: it follows if the pin stays.
                self.filter[line].since = now;
                continue;
            }
            // Back where the filter has it before the count ran out: a
            // spike, if no longer than IC_FS_SPKLEN. A pulse longer than
            // that is passed now (up to the synchroniser's two cycles
            // early), and a pulse of no length — two levels presented at one
            // instant, whose times nobody gave — is passed too rather than
            // judged; its end then waits its turn.
            self.filter[line].since = NEVER;
            let width = now.saturating_sub(filter.since);
            if width == 0 || width > spike {
                moved |= self.apply(line, !level, filter.since, now);
                self.filter[line].since = now;
            }
        }
        self.settle_en();
        moved
    }

    pub(crate) fn read(&mut self, offset: u64, debug: bool) -> u32 {
        if self.cfg.holes.contains(&offset) {
            return 0;
        }
        // What a read of an `IC_CLR_*` register clears.
        let clears = match offset {
            IC_CLR_INTR => INT_LATCHED,
            IC_CLR_RX_UNDER => INT_RX_UNDER,
            IC_CLR_RX_OVER => INT_RX_OVER,
            IC_CLR_TX_OVER => INT_TX_OVER,
            IC_CLR_RD_REQ => INT_RD_REQ,
            IC_CLR_TX_ABRT => INT_TX_ABRT,
            IC_CLR_RX_DONE => INT_RX_DONE,
            IC_CLR_ACTIVITY => INT_ACTIVITY,
            IC_CLR_STOP_DET => INT_STOP_DET,
            IC_CLR_START_DET => INT_START_DET,
            IC_CLR_GEN_CALL => INT_GEN_CALL,
            IC_CLR_RESTART_DET => INT_RESTART_DET,
            _ => 0,
        };
        if clears != 0 {
            if !debug {
                // IC_CLR_ACTIVITY "clears the ACTIVITY interrupt if the I2C
                // is not active anymore"; IC_CLR_INTR clears it regardless
                // (Table 1107 has ACTIVITY cleared by software — where the
                // DW_apb_i2c databook's Table 12 has it set and cleared by
                // hardware, the datasheet wins).
                let clears = if offset == IC_CLR_ACTIVITY && self.status() & STATUS_ACTIVITY != 0 {
                    0
                } else {
                    clears
                };
                self.raw &= !clears;
                if clears & INT_TX_ABRT != 0 {
                    let sbyte = self.abrt_source & ABRT_SBYTE_NORSTRT != 0;
                    self.abrt_source = 0;
                    if sbyte && self.con & CON_RESTART_EN == 0 && self.start_byte() {
                        // "If the source of the ABRT_SBYTE_NORSTRT is not
                        // fixed before attempting to clear this bit, bit 9
                        // clears for one cycle and then gets reasserted."
                        self.abrt_source = ABRT_SBYTE_NORSTRT;
                        self.raw |= INT_TX_ABRT;
                    }
                }
            }
            return 0;
        }
        match offset {
            IC_CON => self.con,
            IC_TAR => self.tar,
            IC_SAR => self.sar,
            IC_DATA_CMD => {
                if debug {
                    return u32::from(self.rx.front().copied().unwrap_or(0));
                }
                match self.rx.pop_front() {
                    Some(word) => u32::from(word),
                    None => {
                        if self.enabled() {
                            self.raw |= INT_RX_UNDER;
                        }
                        0
                    }
                }
            }
            IC_SS_SCL_HCNT => self.ss_hcnt,
            IC_SS_SCL_LCNT => self.ss_lcnt,
            IC_FS_SCL_HCNT => self.fs_hcnt,
            IC_FS_SCL_LCNT => self.fs_lcnt,
            IC_INTR_STAT => self.raw_intr() & self.intr_mask,
            IC_INTR_MASK => self.intr_mask,
            IC_RAW_INTR_STAT => self.raw_intr() & self.cfg.int_mask,
            IC_RX_TL => self.rx_tl,
            IC_TX_TL => self.tx_tl,
            IC_ENABLE => self.enable | if self.abort_req { ENABLE_ABORT } else { 0 },
            IC_STATUS => self.status(),
            IC_TXFLR => self.tx.len() as u32,
            IC_RXFLR => self.rx.len() as u32,
            IC_SDA_HOLD => self.sda_hold,
            IC_TX_ABRT_SOURCE => self.abrt_source,
            IC_SLV_DATA_NACK_ONLY => self.slv_data_nack,
            IC_DMA_CR => self.dma_cr,
            IC_DMA_TDLR => self.dma_tdlr,
            IC_DMA_RDLR => self.dma_rdlr,
            IC_SDA_SETUP => self.sda_setup,
            IC_ACK_GENERAL_CALL => self.ack_general_call,
            // "If IC_ENABLE[0] has been set to 1, bits 2:1 are forced to 0,
            // and bit 0 is forced to 1."
            IC_ENABLE_STATUS if self.enabled() => 1,
            IC_ENABLE_STATUS => u32::from(self.ic_en()) | self.enable_status,
            IC_FS_SPKLEN => self.fs_spklen,
            IC_COMP_PARAM_1 => self.cfg.comp_param_1,
            IC_COMP_VERSION => self.cfg.comp_version,
            IC_COMP_TYPE => self.cfg.comp_type,
            // The rest are holes.
            _ => 0,
        }
    }

    pub(crate) fn write(&mut self, offset: u64, value: u32) {
        self.write_field(offset, value);
        self.settle_en();
    }

    pub(crate) fn write_field(&mut self, offset: u64, value: u32) {
        if self.cfg.holes.contains(&offset) {
            return;
        }
        let disabled = !self.enabled();
        match offset {
            IC_CON if disabled => {
                // "Hardware protects against illegal values being programmed"
                // in SPEED: 0, and a speed above the configuration's, become
                // IC_MAX_SPEED_MODE.
                let con = value & self.cfg.con_mask;
                let speed = (con & CON_SPEED_MASK) >> CON_SPEED_SHIFT;
                self.con = if speed == 0 || speed > self.cfg.max_speed {
                    (con & !CON_SPEED_MASK) | (self.cfg.max_speed << CON_SPEED_SHIFT)
                } else {
                    con
                };
            }
            // Disabled, or (DW_apb_i2c databook, "Dynamic IC_TAR Update")
            // enabled as a master that is not engaged in a transfer — the
            // datasheet's note lifts the databook's empty-TX-FIFO condition.
            IC_TAR if disabled || (self.con & CON_MASTER_MODE != 0 && !self.master_active()) => {
                self.tar = value & self.cfg.tar_mask();
            }
            IC_SAR if disabled => self.sar = value & 0x3ff,
            IC_DATA_CMD => {
                // Disabled, the FIFO is held in reset; after an abort it is
                // held flushed until IC_CLR_TX_ABRT is read.
                if disabled || self.raw & INT_TX_ABRT != 0 {
                    return;
                }
                if self.con & CON_MASTER_MODE == 0 && value & u32::from(CMD_READ) != 0 {
                    // A read command from a slave: `ABRT_SLVRD_INTX`.
                    self.slave_abort(ABRT_SLVRD_INTX);
                    return;
                }
                if self.tx.len() < self.cfg.depth {
                    self.tx.push_back(value as u16 & self.cfg.cmd_mask());
                } else {
                    self.raw |= INT_TX_OVER;
                }
            }
            // "The minimum valid value is 6 [8]; hardware prevents values
            // less than this being written, and if attempted results in 6 [8]
            // being set" (each register's description).
            IC_SS_SCL_HCNT if disabled => self.ss_hcnt = (value & 0xffff).max(HCNT_MIN),
            IC_SS_SCL_LCNT if disabled => self.ss_lcnt = (value & 0xffff).max(LCNT_MIN),
            IC_FS_SCL_HCNT if disabled => self.fs_hcnt = (value & 0xffff).max(HCNT_MIN),
            IC_FS_SCL_LCNT if disabled => self.fs_lcnt = (value & 0xffff).max(LCNT_MIN),
            IC_INTR_MASK => self.intr_mask = value & self.cfg.int_mask,
            IC_RX_TL => self.rx_tl = (value & 0xff).min(self.cfg.depth as u32 - 1),
            IC_TX_TL => self.tx_tl = (value & 0xff).min(self.cfg.depth as u32 - 1),
            IC_ENABLE => {
                let was = self.enabled();
                self.enable = value & (ENABLE_ENABLE | ENABLE_TX_CMD_BLOCK);
                match (was, self.enabled()) {
                    (true, false) => self.disable(),
                    (false, true) => {
                        self.need_start = true;
                        self.enable_status = 0;
                    }
                    _ => {}
                }
                // "The software can set this bit only when ENABLE is already
                // set", and cannot clear it.
                if was && self.enabled() && value & ENABLE_ABORT != 0 {
                    self.abort_req = true;
                }
            }
            IC_SDA_HOLD if disabled => self.sda_hold = value & 0x00ff_ffff,
            // "A write can occur on this register if both ... DW_apb_i2c is
            // disabled ... Slave part is inactive (IC_STATUS[6] = 0)".
            IC_SLV_DATA_NACK_ONLY if disabled && !self.slave.active() => {
                self.slv_data_nack = value & 1;
            }
            IC_DMA_CR => self.dma_cr = value & 0x3,
            IC_DMA_TDLR => self.dma_tdlr = value & (self.cfg.depth as u32 - 1),
            IC_DMA_RDLR => self.dma_rdlr = value & (self.cfg.depth as u32 - 1),
            IC_SDA_SETUP if disabled => self.sda_setup = value & 0xff,
            IC_ACK_GENERAL_CALL => self.ack_general_call = value & 1,
            // "Attempting to program a value smaller than one results in the
            // value one being written" (§12.2.11).
            IC_FS_SPKLEN if disabled => self.fs_spklen = (value & 0xff).max(1),
            _ => {}
        }
    }
}

pub(crate) fn save_outcome(w: &mut ChunkWriter<'_>, outcome: Outcome) -> Result<()> {
    w.write_bool(outcome.rx.is_some())?;
    w.write_u8(outcome.rx.unwrap_or(0))?;
    w.write_u32(outcome.abort)?;
    w.write_bool(outcome.stop_det)?;
    w.write_bool(outcome.open)?;
    w.write_bool(outcome.read)
}

pub(crate) fn load_outcome(r: &mut ChunkReader<'_>) -> Result<Outcome> {
    let has_rx = r.read_bool()?;
    let rx = r.read_u8()?;
    Ok(Outcome {
        rx: has_rx.then_some(rx),
        abort: r.read_u32()?,
        stop_det: r.read_bool()?,
        open: r.read_bool()?,
        read: r.read_bool()?,
    })
}

/// The three outputs, once a board connects them.
#[derive(Debug, Default)]
pub(crate) struct Outputs {
    pub(crate) irq: Option<WireSource>,
    pub(crate) tx_dreq: Option<WireSource>,
    pub(crate) rx_dreq: Option<WireSource>,
}

/// The register block and the engine behind it.
pub(crate) struct Engine {
    pub(crate) state: Mutex<State>,
    pub(crate) bus: Arc<I2cBus>,
    pub(crate) outputs: Mutex<Outputs>,
    /// The lock-free half of the lazy contract.
    pub(crate) tick: AtomicU64,
    pub(crate) next_event: AtomicU64,
    pub(crate) lazy: LazyLink,
    /// The pins, once a board has said where they are.
    pub(crate) io: Mutex<Option<Arc<dyn Lines>>>,
    /// A command is waiting for a line: a pin moving is worth a look.
    pub(crate) waiting: AtomicBool,
    /// Enabled: an edge on a line may be a START, a STOP or a slave's clock.
    pub(crate) live: AtomicBool,
    /// The lines carry something of this block's — a command bit by bit, a
    /// clock held, a slave listening — so a register access says when it is
    /// made ([`Lines::mark`]).
    pub(crate) marks: AtomicBool,
    /// [`Engine::pump_at`] is running, and was asked for again meanwhile: a
    /// level it drove came back through the pins.
    pub(crate) pumping: AtomicBool,
    pub(crate) again: AtomicBool,
}

impl fmt::Debug for Engine {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Engine");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Engine {
    pub(crate) fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NEVER => None,
            at => Some(at),
        }
    }

    /// Republish what the lock-free lazy surface reads.
    pub(crate) fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let wire = state.flight.and_then(|f| f.wire);
        // A command on the lines is due when its next edge is, however long
        // ago that should have been.
        let next = match wire {
            Some(wire) if wire.at != NEVER => wire.at.max(state.tick.saturating_add(1)),
            Some(_) => NEVER,
            None => state.flight.map_or(NEVER, |f| f.done_at),
        }
        .min(match state.timer_due() {
            NEVER => NEVER,
            due => due.max(state.tick.saturating_add(1)),
        });
        self.next_event.store(
            if next > state.tick { next } else { NEVER },
            Ordering::Relaxed,
        );
        self.live.store(state.ic_en(), Ordering::Release);
        self.marks.store(
            wire.is_some() || !state.scl_out || state.slave_on(),
            Ordering::Release,
        );
    }

    /// Drive the three outputs from the state. **No lock held.**
    pub(crate) fn refresh_outputs(&self) {
        let (irq, tx, rx) = {
            let state = self.state.lock();
            (
                state.raw_intr() & state.intr_mask != 0,
                state.enabled()
                    && state.dma_cr & DMA_TDMAE != 0
                    && state.raw & INT_TX_ABRT == 0
                    && state.tx.len() <= state.dma_tdlr as usize,
                state.dma_cr & DMA_RDMAE != 0 && state.rx.len() > state.dma_rdlr as usize,
            )
        };
        let (irq_pin, tx_pin, rx_pin) = {
            let outputs = self.outputs.lock();
            (
                outputs.irq.clone(),
                outputs.tx_dreq.clone(),
                outputs.rx_dreq.clone(),
            )
        };
        for (pin, level) in [(irq_pin, irq), (tx_pin, tx), (rx_pin, rx)] {
            if let Some(pin) = pin {
                pin.set(Level::from_bool(level));
            }
        }
    }

    /// Put `plan` on the bus. Returns what happened and how many SCL half
    /// periods it took. **No lock held.**
    pub(crate) fn run(&self, plan: Plan) -> (Outcome, u64) {
        let bus = &*self.bus;
        let mut half = 0u64;
        let mut out = Outcome {
            open: plan.was_open,
            read: plan.was_read,
            ..Outcome::default()
        };
        let stop = |out: &mut Outcome, half: &mut u64| {
            bus.stop();
            *half += u64::from(STOP_HALF_PERIODS);
            out.stop_det = true;
            out.open = false;
        };
        if plan.stop_only {
            stop(&mut out, &mut half);
            return (out, half);
        }
        if plan.abort != 0 {
            out.abort = plan.abort;
            if plan.stop {
                stop(&mut out, &mut half);
            }
            return (out, half);
        }
        if plan.stop_first {
            stop(&mut out, &mut half);
        }
        if let Some(target) = plan.address {
            let dir = if plan.read {
                Direction::Read
            } else {
                Direction::Write
            };
            if plan.sbyte {
                // A START, `0000 0001`, a dummy acknowledge nobody gives,
                // and the repeated START the address then follows
                // (§12.2.6.4). Hardware receivers do not respond to it, so
                // the targets on the named bus are not told of it.
                half += u64::from(START_HALF_PERIODS + BYTE_HALF_PERIODS);
            }
            half += u64::from(START_HALF_PERIODS + BYTE_HALF_PERIODS);
            out.open = true;
            out.read = plan.read;
            let nack = match target {
                Target::Seven(a) => bus
                    .start(Address::Seven(a), dir)
                    .is_ack()
                    .then_some(())
                    .ok_or(ABRT_7B_ADDR_NOACK),
                Target::GeneralCall => bus
                    .start(GENERAL_CALL, Direction::Write)
                    .is_ack()
                    .then_some(())
                    .ok_or(ABRT_GCALL_NOACK),
                Target::Ten(a) => {
                    // UM10204 §3.1.11: the header, the second byte, and for
                    // a read a repeated START with the header again.
                    let address = Address::Ten(a);
                    half += u64::from(BYTE_HALF_PERIODS);
                    if !bus.ten_bit_header((a >> 8) as u8 & 0b11).is_ack() {
                        Err(ABRT_10ADDR1_NOACK)
                    } else if !bus.start(address, Direction::Write).is_ack() {
                        Err(ABRT_10ADDR2_NOACK)
                    } else if plan.read {
                        half += u64::from(START_HALF_PERIODS + BYTE_HALF_PERIODS);
                        bus.start(address, Direction::Read)
                            .is_ack()
                            .then_some(())
                            .ok_or(ABRT_10ADDR1_NOACK)
                    } else {
                        Ok(())
                    }
                }
            };
            if let Err(source) = nack {
                out.abort = source;
                stop(&mut out, &mut half);
                return (out, half);
            }
        }
        half += u64::from(BYTE_HALF_PERIODS);
        if plan.read {
            let ack = if plan.ack { Ack::Ack } else { Ack::Nack };
            out.rx = Some(bus.read(ack));
        } else if !bus.write(plan.data).is_ack() {
            out.abort = ABRT_TXDATA_NOACK;
            stop(&mut out, &mut half);
            return (out, half);
        }
        if plan.stop {
            stop(&mut out, &mut half);
        }
        (out, half)
    }

    pub(crate) fn io(&self) -> Option<Arc<dyn Lines>> {
        self.io.lock().clone()
    }

    /// Whether SCL and SDA are each on a pin and idle high. **No lock
    /// held.**
    pub(crate) fn lines(&self) -> (bool, bool) {
        match self.io() {
            Some(pins) => pins.levels(),
            None => (true, true),
        }
    }

    /// The tick a line that has just moved moved on: the latest instant
    /// anybody gave for the pins, or where the scheduler or this block
    /// stand if later.
    pub(crate) fn edge_tick(&self, pins: &dyn Lines) -> u64 {
        let present = self.lazy.handle().map_or(0, |h| h.present_tick());
        pins.latest()
            .max(present)
            .max(self.tick.load(Ordering::Relaxed))
    }

    /// Put on the pins what the master and the slave between them pull low.
    /// One line at a time, in the order that makes no START or STOP of it:
    /// the clock first when it is going low, SDA first otherwise. **No lock
    /// held.**
    pub(crate) fn drive_pins(&self) {
        let Some(pins) = self.io() else {
            return;
        };
        let (scl_low, sda_low) = {
            let state = self.state.lock();
            (
                !state.scl_out || state.slave.scl_pin,
                !state.sda_out || state.slave.sda_pin,
            )
        };
        let Some((scl_was, sda_was)) = pins.pulled_low() else {
            return;
        };
        let scl = |low: bool| {
            if low != scl_was {
                pins.pull(true, low);
            }
        };
        let sda = |low: bool| {
            if low != sda_was {
                pins.pull(false, low);
            }
        };
        if scl_low && !scl_was {
            scl(scl_low);
            sda(sda_low);
        } else {
            sda(sda_low);
            scl(scl_low);
        }
    }

    /// What `plan` is on the lines, item by item, with what the targets on
    /// the named bus contribute to each: they are asked here, in order, as
    /// [`Engine::run`] asks them — but a byte nobody on the named bus
    /// acknowledges is not the end of it, because something on the pins
    /// may. **No lock held.**
    pub(crate) fn script(&self, plan: Plan) -> Wire {
        let bus = &*self.bus;
        let mut wire = Wire {
            items: [Item::Stop; MAX_ITEMS],
            len: 0,
            idx: 0,
            phase: PH_SDA,
            bit: 0,
            shift: 0,
            acked: false,
            at: 0,
            out: Outcome {
                open: plan.was_open,
                read: plan.was_read,
                ..Outcome::default()
            },
        };
        if plan.stop_only {
            bus.stop();
            wire.push(Item::Stop);
            return wire;
        }
        if plan.abort != 0 {
            wire.out.abort = plan.abort;
            if plan.stop {
                bus.stop();
                wire.push(Item::Stop);
            }
            return wire;
        }
        if plan.stop_first {
            bus.stop();
            wire.push(Item::Stop);
        }
        if let Some(target) = plan.address {
            let dir = if plan.read {
                Direction::Read
            } else {
                Direction::Write
            };
            wire.out.read = plan.read;
            if plan.sbyte {
                // §12.2.6.4, Figure 79: the START byte and its dummy
                // acknowledge, after which the address's START is a
                // repeated one.
                wire.push(Item::Start);
                wire.push(Item::Tx {
                    byte: START_BYTE,
                    ack: false,
                    nack: ABRT_SBYTE_ACKDET,
                });
            }
            wire.push(Item::Start);
            match target {
                Target::Seven(a) => wire.push(Item::Tx {
                    byte: (a << 1) | dir.bit(),
                    ack: bus.start(Address::Seven(a), dir).is_ack(),
                    nack: ABRT_7B_ADDR_NOACK,
                }),
                Target::GeneralCall => wire.push(Item::Tx {
                    byte: 0,
                    ack: bus.start(GENERAL_CALL, Direction::Write).is_ack(),
                    nack: ABRT_GCALL_NOACK,
                }),
                Target::Ten(a) => {
                    let address = Address::Ten(a);
                    let high = (a >> 8) as u8 & 0b11;
                    let header = 0xf0 | (high << 1);
                    wire.push(Item::Tx {
                        byte: header,
                        ack: bus.ten_bit_header(high).is_ack(),
                        nack: ABRT_10ADDR1_NOACK,
                    });
                    wire.push(Item::Tx {
                        byte: a as u8,
                        ack: bus.start(address, Direction::Write).is_ack(),
                        nack: ABRT_10ADDR2_NOACK,
                    });
                    if plan.read {
                        wire.push(Item::Start);
                        wire.push(Item::Tx {
                            byte: header | 1,
                            ack: bus.start(address, Direction::Read).is_ack(),
                            nack: ABRT_10ADDR1_NOACK,
                        });
                    }
                }
            }
        }
        if plan.read {
            let ack = if plan.ack { Ack::Ack } else { Ack::Nack };
            wire.push(Item::Rx {
                byte: bus.read(ack),
                ack: plan.ack,
                wait: !plan.stop,
            });
        } else {
            wire.push(Item::Tx {
                byte: plan.data,
                ack: bus.write(plan.data).is_ack(),
                nack: ABRT_TXDATA_NOACK,
            });
        }
        if plan.stop {
            bus.stop();
            wire.push(Item::Stop);
        }
        wire
    }

    /// Run the engine up to the tick the state stands at. **No lock held**:
    /// the bus is an outward call.
    pub(crate) fn pump(&self) {
        self.pump_at(None);
    }

    /// [`Engine::pump`] for a register write: `writer` is where the
    /// processor making it stands, which is where an edge it causes
    /// happens.
    pub(crate) fn pump_at(&self, writer: Option<u64>) {
        if self.pumping.swap(true, Ordering::AcqRel) {
            // Reached from inside itself: an edge this drove came back
            // through the pins. The pass under way goes round again.
            self.again.store(true, Ordering::Release);
            return;
        }
        loop {
            self.again.store(false, Ordering::Release);
            self.pump_once(writer);
            if !self.again.load(Ordering::Acquire) {
                break;
            }
        }
        self.pumping.store(false, Ordering::Release);
        {
            let state = self.state.lock();
            self.republish(&state);
        }
        self.refresh_outputs();
    }

    pub(crate) fn pump_once(&self, writer: Option<u64>) {
        let pins = self.io();
        // The latest instant anybody has given for the pins: this write's,
        // or the one whose effect on a line brought the engine here.
        let hint = writer
            .unwrap_or(0)
            .max(pins.as_ref().map_or(0, |pins| pins.latest()));
        // What the slave's filters and timed lines owe up to this instant.
        let timed = {
            let mut state = self.state.lock();
            let now = state.tick.max(hint);
            state.timers(now)
        };
        if timed {
            self.drive_pins();
        }
        loop {
            // The command on the lines, as far as it goes now.
            if let Some(pins) = &pins {
                loop {
                    let (scl, sda) = pins.levels();
                    let (result, now) = {
                        let mut state = self.state.lock();
                        if state.flight.is_none_or(|f| f.wire.is_none()) {
                            break;
                        }
                        let now = state.tick.max(hint);
                        (state.wire_step(now, scl, sda), now)
                    };
                    if result & WIRE_ABORTED != 0 {
                        // The named bus was not told when its own targets
                        // declined: the transfer went on for the pins.
                        self.bus.stop();
                    }
                    if result & WIRE_DROVE == 0 {
                        break;
                    }
                    // Whoever the edge reaches learns when it happened.
                    pins.mark(now);
                    self.drive_pins();
                }
            }
            let (scl, sda) = self.lines();
            let wired = pins.as_ref().is_some_and(|pins| pins.observed());
            let plan = {
                let mut state = self.state.lock();
                // A master holding the clock between two commands is not
                // waiting for it, and what SDA shows is then its own affair;
                // on observed lines somebody else's transfer is a busy bus —
                // unless it began too recently for this master's input path
                // to have seen it, in which case the two START together and
                // contend (§12.2.8).
                let held = !state.scl_out;
                let now = state.tick.max(hint);
                let unseen = wired
                    && state.bus_busy
                    && now < state.busy_at.saturating_add(state.input_ticks());
                let free = !(wired && state.bus_busy) || unseen;
                let scl = (scl && free) || held;
                let plan = state.step(scl, sda || held || unseen);
                let waiting = !scl && plan.is_none() && !state.tx.is_empty();
                self.waiting.store(waiting, Ordering::Release);
                plan
            };
            let Some(plan) = plan else { break };
            if wired {
                let mut wire = self.script(plan);
                let mut state = self.state.lock();
                let (held_at, hold) = (state.scl_t0, state.hold_ticks());
                let idle = state.scl_out;
                if let Some(flight) = &mut state.flight
                    && flight.outcome.is_none()
                {
                    wire.at = if idle {
                        flight.start.max(hint)
                    } else {
                        held_at.saturating_add(hold)
                    };
                    flight.wire = Some(wire);
                }
                continue;
            }
            // Nobody is watching: the lines show their idle levels, and a
            // clock held for a transfer that was watched is let go.
            let held = {
                let mut state = self.state.lock();
                let held = !(state.scl_out && state.sda_out);
                state.scl_out = true;
                state.sda_out = true;
                held
            };
            if held {
                self.drive_pins();
            }
            let (outcome, half) = self.run(plan);
            let mut state = self.state.lock();
            let ticks = (half * state.scl_ticks()).div_ceil(2);
            if let Some(flight) = &mut state.flight
                && flight.outcome.is_none()
            {
                flight.done_at = flight.start.saturating_add(ticks);
                flight.outcome = Some(outcome);
            }
        }
        let stretched = self
            .state
            .lock()
            .flight
            .is_some_and(|f| f.wire.is_some_and(|w| w.at == NEVER));
        if stretched {
            self.waiting.store(true, Ordering::Release);
        }
    }

    /// The lines moved: an edge for the slave and for the bus-busy watch —
    /// through the spike filters while the slave listens, when its time
    /// comes. **No lock held.**
    pub(crate) fn edges(&self, pins: &dyn Lines) {
        let (scl, sda) = pins.levels();
        let now = self.edge_tick(pins);
        let (moved, due) = {
            let mut state = self.state.lock();
            let before = self.next_event.load(Ordering::Relaxed);
            let moved = state.raw_edge(now, scl, sda);
            // A filtered edge now due, or one this edge consumed: either way
            // the event published before is not the device's any more, and
            // a stale one would stop the next catch-up short of it.
            self.republish(&state);
            let due =
                state.timer_due() != NEVER || self.next_event.load(Ordering::Relaxed) != before;
            (moved, due)
        };
        self.drive_pins();
        if moved {
            self.refresh_outputs();
        }
        if due && let Some(handle) = self.lazy.handle() {
            // A filtered edge or a slave's line is due: the round must end
            // there.
            handle.event_moved();
        }
    }

    /// Take the lines as they are, without making an edge of the difference
    /// from what was last seen: after a reset, an enable or a change of the
    /// mux. §12.2.10.1.1 warns that the part itself can take a false START
    /// there; the model does not.
    pub(crate) fn resync(&self) {
        let Some(pins) = self.io() else {
            return;
        };
        let (scl, sda) = pins.levels();
        let moved = {
            let mut state = self.state.lock();
            state.slave.scl = scl;
            state.slave.sda = sda;
            state.filter = [
                Filter {
                    raw: scl,
                    since: NEVER,
                },
                Filter {
                    raw: sda,
                    since: NEVER,
                },
            ];
            // A filtered edge that was due is gone with it: what was
            // published must not stop the next catch-up short.
            let before = self.next_event.load(Ordering::Relaxed);
            self.republish(&state);
            self.next_event.load(Ordering::Relaxed) != before
        };
        if moved && let Some(handle) = self.lazy.handle() {
            handle.event_moved();
        }
    }

    pub(crate) fn advance_to(&self, tick: u64) {
        // An edge on the lines happens at its own tick, which a jump past
        // several of them must not move: stop at each.
        loop {
            {
                let mut state = self.state.lock();
                if tick <= state.tick {
                    return;
                }
                if state.flight.is_none()
                    && state.tx.is_empty()
                    && !state.abort_req
                    && state.timer_due() == NEVER
                {
                    // Idle: nothing the engine could start or finish, and
                    // every output a function of registers that did not
                    // move. This is every round of a board whose firmware
                    // does not use the block.
                    state.tick = tick;
                    self.tick.store(tick, Ordering::Relaxed);
                    return;
                }
                let edge = state
                    .flight
                    .and_then(|f| f.wire)
                    .map_or(NEVER, |w| w.at)
                    .min(state.timer_due())
                    .max(state.tick.saturating_add(1));
                state.tick = tick.min(edge);
            }
            self.pump();
        }
    }
}

impl Engine {
    /// Every register back to its reset value, for a machine reset or the
    /// `RESETS` line. Called with no lock held.
    pub(crate) fn reset_registers(&self) {
        let open = {
            let mut state = self.state.lock();
            let open = state.open;
            *state = State {
                tick: state.tick,
                ..State::power_on(state.cfg)
            };
            self.republish(&state);
            open
        };
        self.waiting.store(false, Ordering::Release);
        if open {
            // The lines are released, which the targets see as a STOP.
            self.bus.stop();
        }
        self.resync();
        self.drive_pins();
        self.refresh_outputs();
    }
}

impl Engine {
    /// A line may have come up: let a command that was waiting for it go.
    pub(crate) fn lines_moved(&self) {
        if self.waiting.load(Ordering::Acquire) {
            self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
            self.pump();
            // The engine may have an edge due that no register access
            // armed: the round must end there.
            if let Some(handle) = self.lazy.handle() {
                handle.event_moved();
            }
        }
    }
}

impl Engine {
    /// Where the processor making this access stands on the pins' clock,
    /// noted for whoever the access moves a line under
    /// ([`Lines::mark`]) — asked only while the lines carry something
    /// of this block's or somebody watches them.
    pub(crate) fn mark(&self, attrs: MemAttrs) -> Option<u64> {
        let pins = self.io()?;
        if !self.marks.load(Ordering::Acquire) && !pins.observed() {
            return None;
        }
        let at = pins.now(attrs.requester.0);
        pins.mark(at);
        Some(at)
    }
}

impl Engine {
    /// A controller in its power-on state, master of `bus`.
    pub(crate) fn new(bus: Arc<I2cBus>, cfg: &'static Config) -> Engine {
        Engine {
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on(cfg)),
            bus,
            outputs: Mutex::with_rank(LockRank::WIRE, Outputs::default()),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: LazyLink::new(),
            io: Mutex::with_rank(LockRank::LEAF, None),
            waiting: AtomicBool::new(false),
            live: AtomicBool::new(false),
            marks: AtomicBool::new(false),
            pumping: AtomicBool::new(false),
            again: AtomicBool::new(false),
        }
    }

    /// Put the controller on `lines`, or take it off its pins.
    pub(crate) fn set_lines(&self, lines: Option<Arc<dyn Lines>>) {
        *self.io.lock() = lines;
    }

    /// Connect output `which` — 0 the interrupt, 1 the transmit DMA
    /// request, 2 the receive one — and drive it.
    pub(crate) fn set_output(&self, which: usize, source: WireSource) {
        {
            let mut outputs = self.outputs.lock();
            match which {
                0 => outputs.irq = Some(source),
                1 => outputs.tx_dreq = Some(source),
                _ => outputs.rx_dreq = Some(source),
            }
        }
        self.refresh_outputs();
    }

    /// A register read, caught up and with its side effects. With
    /// `attrs.debug` it is answered from where the device stands and
    /// changes nothing.
    pub(crate) fn reg_read(&self, offset: u64, attrs: MemAttrs) -> u32 {
        if attrs.debug {
            // Answered from where the device stands; a debug read changes
            // nothing.
            return self.state.lock().read(offset, true);
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let at = self.mark(attrs);
        let (value, held) = {
            let mut state = self.state.lock();
            let now = state.tick.max(at.unwrap_or(0));
            // What the filters owed before this instant, first.
            let timed = state.timers(now);
            let value = state.read(offset, false);
            // A read that made room in the RX FIFO lets a held clock go.
            let held = state.slave.hold != HOLD_NONE;
            state.slave_service(now);
            state.slave_settle(now);
            (value, held || timed)
        };
        if held {
            self.drive_pins();
        }
        // Reading IC_CLR_TX_ABRT lets the FIFO go, and a command may be
        // waiting behind TX_CMD_BLOCK or an abort request.
        self.pump_at(at);
        self.lazy.settle(self.next_event_tick());
        value
    }

    /// A register write of what `value` makes of the register's current
    /// contents (read without side effects) — the word itself for a plain
    /// write, a read-modify-write for an interposer's alias.
    ///
    /// # Errors
    ///
    /// A debug write could put a command on the bus; it is refused rather
    /// than guessed at.
    pub(crate) fn reg_write(
        &self,
        offset: u64,
        attrs: MemAttrs,
        value: impl FnOnce(u32) -> u32,
    ) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let at = self.mark(attrs);
        let enabled = {
            let mut state = self.state.lock();
            let now = state.tick.max(at.unwrap_or(0));
            state.timers(now);
            let value = value(state.read(offset, true));
            let was = state.ic_en();
            state.write(offset, value);
            state.slave_service(now);
            state.slave_settle(now);
            // Enabled from idle: whatever is on the lines is where the input
            // path starts. A block enabled again before it went idle has been
            // following them all along.
            !was && state.enabled()
        };
        if enabled {
            // Whatever is on the lines is where they start from.
            self.resync();
        }
        self.drive_pins();
        self.pump_at(at);
        self.lazy.settle(self.next_event_tick());
        Ok(())
    }

    /// The controller's part of a snapshot: every register, both FIFOs, the
    /// command in flight, the lines, the slave, the open transaction.
    pub(crate) fn save_state(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.state.lock().clone();
        for word in [
            state.con,
            state.tar,
            state.sar,
            state.ss_hcnt,
            state.ss_lcnt,
            state.fs_hcnt,
            state.fs_lcnt,
            state.intr_mask,
            state.raw,
            state.rx_tl,
            state.tx_tl,
            state.enable,
            state.sda_hold,
            state.abrt_source,
            state.slv_data_nack,
            state.dma_cr,
            state.dma_tdlr,
            state.dma_rdlr,
            state.sda_setup,
            state.ack_general_call,
            state.fs_spklen,
        ] {
            w.write_u32(word)?;
        }
        for fifo in [&state.tx, &state.rx] {
            w.write_u8(fifo.len() as u8)?;
            for word in fifo {
                w.write_u16(*word)?;
            }
        }
        let flight = state
            .flight
            .filter(|f| f.outcome.is_some() || f.wire.is_some());
        w.write_bool(flight.is_some())?;
        let (start, done_at, outcome) = flight.map_or((0, NEVER, Outcome::default()), |f| {
            (f.start, f.done_at, f.outcome.unwrap_or_default())
        });
        w.write_u64(start)?;
        w.write_u64(done_at)?;
        save_outcome(w, outcome)?;
        // The command on the lines, if it is there.
        let wire = flight.and_then(|f| f.wire);
        w.write_bool(wire.is_some())?;
        if let Some(wire) = wire {
            for item in wire.items {
                let (kind, byte, ack, nack) = match item {
                    Item::Start => (0, 0, false, 0),
                    Item::Stop => (1, 0, false, 0),
                    Item::Tx { byte, ack, nack } => (2, byte, ack, nack),
                    Item::Rx { byte, ack, wait } => (3, byte, ack, u32::from(wait)),
                };
                w.write_u8(kind)?;
                w.write_u8(byte)?;
                w.write_bool(ack)?;
                w.write_u32(nack)?;
            }
            for byte in [wire.len, wire.idx, wire.phase, wire.bit, wire.shift] {
                w.write_u8(byte)?;
            }
            w.write_bool(wire.acked)?;
            w.write_u64(wire.at)?;
            save_outcome(w, wire.out)?;
        }
        w.write_bool(state.scl_out)?;
        w.write_bool(state.sda_out)?;
        w.write_u64(state.scl_t0)?;
        w.write_bool(state.bus_busy)?;
        w.write_u64(state.busy_at)?;
        for filter in state.filter {
            w.write_bool(filter.raw)?;
            w.write_u64(filter.since)?;
        }
        w.write_u32(state.enable_status)?;
        let slave = state.slave;
        for flag in [
            slave.scl,
            slave.sda,
            slave.read,
            slave.addressed,
            slave.first,
            slave.ten_second,
            slave.ten_matched,
            slave.acked,
            slave.sda_low,
            slave.scl_low,
            slave.sda_pin,
            slave.scl_pin,
        ] {
            w.write_bool(flag)?;
        }
        for at in [slave.sda_at, slave.scl_at, slave.fell_at] {
            w.write_u64(at)?;
        }
        for byte in [
            slave.phase as u8,
            slave.count,
            slave.shift,
            slave.hold,
            slave.pending,
            slave.tx,
        ] {
            w.write_u8(byte)?;
        }
        for flag in [
            state.open,
            state.open_read,
            state.need_start,
            state.first_rx,
            state.abort_req,
        ] {
            w.write_bool(flag)?;
        }
        w.write_u64(state.tick)?;
        // Which targets took the open transfer is routing the fabric holds
        // and no device's chunk does (`I2cBus::restore_transaction`).
        Transaction::save(self.bus.transaction(), w)?;
        // Not a register, and not derivable: it says what the last look at
        // the lines found, and decides whether the next pin edge is one.
        w.write_bool(self.waiting.load(Ordering::Acquire))
        // The output wires are wiring, not chip state.
    }

    /// Read what [`Engine::save_state`] wrote, and drive the outputs.
    pub(crate) fn load_state(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let cfg = self.state.lock().cfg;
        let top = cfg.depth as u32 - 1;
        let mut state = State::power_on(cfg);
        state.con = r.read_u32()? & cfg.con_mask;
        state.tar = r.read_u32()? & cfg.tar_mask();
        state.sar = r.read_u32()? & 0x3ff;
        state.ss_hcnt = r.read_u32()? & 0xffff;
        state.ss_lcnt = r.read_u32()? & 0xffff;
        state.fs_hcnt = r.read_u32()? & 0xffff;
        state.fs_lcnt = r.read_u32()? & 0xffff;
        state.intr_mask = r.read_u32()? & cfg.int_mask;
        state.raw = r.read_u32()? & INT_LATCHED;
        state.rx_tl = r.read_u32()?.min(top);
        state.tx_tl = r.read_u32()?.min(top);
        state.enable = r.read_u32()? & (ENABLE_ENABLE | ENABLE_TX_CMD_BLOCK);
        state.sda_hold = r.read_u32()? & 0x00ff_ffff;
        state.abrt_source = r.read_u32()?;
        state.slv_data_nack = r.read_u32()? & 1;
        state.dma_cr = r.read_u32()? & 0x3;
        state.dma_tdlr = r.read_u32()? & top;
        state.dma_rdlr = r.read_u32()? & top;
        state.sda_setup = r.read_u32()? & 0xff;
        state.ack_general_call = r.read_u32()? & 1;
        state.fs_spklen = r.read_u32()? & 0xff;
        for fifo in [&mut state.tx, &mut state.rx] {
            let len = usize::from(r.read_u8()?);
            if len > cfg.depth {
                return Err(Error::State("an I2C snapshot overfills a FIFO".to_string()));
            }
            for _ in 0..len {
                fifo.push_back(r.read_u16()? & 0xfff);
            }
        }
        let in_flight = r.read_bool()?;
        let start = r.read_u64()?;
        let done_at = r.read_u64()?;
        let outcome = load_outcome(r)?;
        let wire = if r.read_bool()? {
            let mut items = [Item::Stop; MAX_ITEMS];
            for item in &mut items {
                let (kind, byte, ack, nack) =
                    (r.read_u8()?, r.read_u8()?, r.read_bool()?, r.read_u32()?);
                *item = match kind {
                    0 => Item::Start,
                    2 => Item::Tx { byte, ack, nack },
                    3 => Item::Rx {
                        byte,
                        ack,
                        wait: nack != 0,
                    },
                    _ => Item::Stop,
                };
            }
            Some(Wire {
                items,
                len: r.read_u8()?.min(MAX_ITEMS as u8),
                idx: r.read_u8()?.min(MAX_ITEMS as u8),
                phase: r.read_u8()?.min(PH_HOLD),
                bit: r.read_u8()?.min(8),
                shift: r.read_u8()?,
                acked: r.read_bool()?,
                at: r.read_u64()?,
                out: load_outcome(r)?,
            })
        } else {
            None
        };
        state.flight = in_flight.then_some(Flight {
            start,
            done_at,
            // A command on the lines has no outcome until they give it one.
            outcome: wire.is_none().then_some(outcome),
            wire,
        });
        state.scl_out = r.read_bool()?;
        state.sda_out = r.read_bool()?;
        state.scl_t0 = r.read_u64()?;
        state.bus_busy = r.read_bool()?;
        state.busy_at = r.read_u64()?;
        for filter in &mut state.filter {
            *filter = Filter {
                raw: r.read_bool()?,
                since: r.read_u64()?,
            };
        }
        state.enable_status =
            r.read_u32()? & (ENSTAT_SLV_DISABLED_WHILE_BUSY | ENSTAT_SLV_RX_DATA_LOST);
        state.slave = Slave {
            scl: r.read_bool()?,
            sda: r.read_bool()?,
            read: r.read_bool()?,
            addressed: r.read_bool()?,
            first: r.read_bool()?,
            ten_second: r.read_bool()?,
            ten_matched: r.read_bool()?,
            acked: r.read_bool()?,
            sda_low: r.read_bool()?,
            scl_low: r.read_bool()?,
            sda_pin: r.read_bool()?,
            scl_pin: r.read_bool()?,
            sda_at: r.read_u64()?,
            scl_at: r.read_u64()?,
            fell_at: r.read_u64()?,
            phase: SlavePhase::from_u8(r.read_u8()?),
            count: r.read_u8()?.min(8),
            shift: r.read_u8()?,
            hold: r.read_u8()?.min(HOLD_RX),
            pending: r.read_u8()?,
            tx: r.read_u8()?,
        };
        state.open = r.read_bool()?;
        state.open_read = r.read_bool()?;
        state.need_start = r.read_bool()?;
        state.first_rx = r.read_bool()?;
        state.abort_req = r.read_bool()?;
        state.tick = r.read_u64()?;
        let transaction = Transaction::load(r)?;
        self.waiting.store(r.read_bool()?, Ordering::Release);
        {
            let mut held = self.state.lock();
            *held = state;
            self.republish(&held);
        }
        if let Some(transaction) = transaction {
            self.bus.restore_transaction(transaction);
        }
        self.refresh_outputs();
        Ok(())
    }
}
